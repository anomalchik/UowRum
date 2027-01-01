// Reconstruction core behind org.uowrum.app.Core.
#include "exchange.hpp"
#include <jni.h>
#include <uowrum/depth.hpp>
#include <uowrum/io.hpp>
#include <uowrum/mesh.hpp>
#include <uowrum/outline.hpp>
#include <uowrum/pair_report.hpp>
#include <uowrum/preview.hpp>
#include <uowrum/sfm.hpp>
#include <uowrum/spinner.hpp>
#include <uowrum/tracker.hpp>
#include <meshoptimizer.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <thread>
#include <sys/resource.h>
#include <unistd.h>

using namespace ur;
namespace {
using exchange::completed,exchange::marker,exchange::names,exchange::stages;
constexpr int ready=7,failed=-1;
std::atomic<int> packed{0}; // percent
std::atomic<int> stage{0};
std::atomic<double> fraction{0};
std::atomic<int64_t> began{0};
std::mutex guard;
std::string failure,place; // place: results folder of the last calculation

int64_t now() {
    return std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
void reconstruct(const fs::path& photos,const fs::path& run,bool fresh,bool table,const std::vector<std::string>& excluded) {
    const auto project=exchange::chosen(photos,table,excluded);
    const bool masks=!project.views.empty() && project.views.front().mask.has_value();
    if (project.views.size()<2) throw std::runtime_error("Need at least two photographs");
    int done=fresh?0:completed(run);
    if (done && names(loadProject(run/"input"))!=names(project)) done=0;
    if (!done) {
        fs::remove_all(run);
        fs::create_directories(run);
        saveProject(project,run/"input");
    }
    auto step=[&](int k,std::initializer_list<const char*> unfinished,const auto& work) {
        if (k<=done) return;
        // Leftovers of a stage that was interrupted.
        for (auto name:unfinished) fs::remove_all(run/name);
        fraction=0;
        began=now();
        stage=k;
        work(Progress{[](double f){fraction=f;}});
        std::ofstream file(marker(run,k));
        file<<now()-began<<'\n';
        file.close();
        if (!file) throw std::runtime_error("Cannot write the result, storage may be full");
    };
    step(1,{"pairs","poses"},[&](const Progress& progress) {
        // Long series compare neighbours only, as on the desktop.
        PairOptions pairs;
        pairs.closedLoop=table;
        if (!table && project.views.size()<=100) pairs.window.reset();
        analyzeSeries(project,pairs,masks,run/"pairs",MatchProfile::thorough,progress.range(0,.95));
        AlignOptions options;
        options.calibrate=options.deferCloud=true;
        options.guideMasks=masks;
        if (table) options.solver=TableSolver::hybrid;
        options.progress=progress.range(.95,1);
        alignProject(project,run/"pairs",run/"poses",options);
    });
    step(2,{"poses/sparse.ply"},[&](const Progress& progress) { buildSparseCloud(project,run/"poses",progress); });
    StereoOptions stereo;
    stereo.side=1600;
    auto dense=[&](DensePass pass,const Progress& progress) {
        reconstructDense(project,run/"poses",run/"dense",masks,true,false,false,false,false,pass,progress,0,stereo);
    };
    step(3,{"dense"},[&](const Progress& progress) { dense(DensePass::maps,progress); });
    step(4,{"dense/dense.ply","dense/dense.json"},[&](const Progress& progress) { dense(DensePass::fusion,progress); });
    step(5,{"mesh"},[&](const Progress& progress) {
        MeshOptions options;
        options.poisson=options.denoise=options.photoColors=true;
        options.refine=1;
        options.subject=!masks;
        options.maxFaces=2500000;
        options.progress=progress;
        reconstructMesh(project,run/"poses",run/"dense",run/"mesh",options);
    });
    step(6,{"export"},[&](const Progress& progress) {
        textureMesh(project,run/"poses",run/"dense",run/"mesh",run/"export",4096,progress);
    });
}

struct Model {
    std::vector<uint8_t> vertices,indices,image;
    std::array<float,4> frame{};
    int kind{};
};
template<class T> std::vector<uint8_t> bytes(const std::vector<T>& values) {
    std::vector<uint8_t> out(values.size()*sizeof(T));
    if (!out.empty()) std::memcpy(out.data(),values.data(),out.size());
    return out;
}
// Medians keep distant scraps of the background from shrinking the object.
void centre(Model& m,size_t stride) {
    const size_t n=m.vertices.size()/stride,skip=std::max<size_t>(1,n/20000);
    std::vector<std::array<float,3>> points;
    for (size_t i=0;i<n;i+=skip) std::memcpy(points.emplace_back().data(),m.vertices.data()+i*stride,12);
    if (points.empty()) throw std::runtime_error("Empty model");
    std::vector<float> values(points.size());
    auto quantile=[&](double q) {
        const auto at=values.begin()+ptrdiff_t(q*double(values.size()-1));
        std::nth_element(values.begin(),at,values.end());
        return *at;
    };
    for (size_t k=0;k<3;++k) {
        for (size_t i=0;i<points.size();++i) values[i]=points[i][k];
        m.frame[k]=quantile(.5);
    }
    for (size_t i=0;i<points.size();++i)
        values[i]=std::hypot(points[i][0]-m.frame[0],points[i][1]-m.frame[1],points[i][2]-m.frame[2]);
    m.frame[3]=std::max(quantile(.8),1e-9f);
}
// Order that suits the graphics processor. A mesh without texture is on screen only while the texture
// is being calculated: a coarse one leaves the phone responsive.
void lighten(Model& m,size_t stride) {
    if (m.indices.empty()) return;
    const size_t n=m.vertices.size()/stride,limit=3*300000;
    std::vector<uint32_t> index(m.indices.size()/4);
    std::memcpy(index.data(),m.indices.data(),m.indices.size());
    if (m.kind==1 && index.size()>limit)
        index.resize(meshopt_simplifySloppy(index.data(),index.data(),index.size(),reinterpret_cast<const float*>(m.vertices.data()),
                                            n,stride,nullptr,limit,1.f,nullptr));
    meshopt_optimizeVertexCache(index.data(),index.data(),index.size(),n);
    std::vector<uint8_t> used(m.vertices.size());
    used.resize(stride*meshopt_optimizeVertexFetch(used.data(),index.data(),index.size(),m.vertices.data(),n,stride));
    m.vertices=std::move(used);
    m.indices=bytes(index);
}
std::unique_ptr<Model> newest(const fs::path& run) {
    const int done=completed(run);
    if (done<2) return {};
    auto m=std::make_unique<Model>();
    if (done==stages) {
        std::ifstream in(run/"export/model.glb",std::ios::binary);
        in.exceptions(std::ios::failbit|std::ios::badbit);
        uint32_t head[5];
        in.read(reinterpret_cast<char*>(head),sizeof(head));
        std::string text(head[3],'\0');
        in.read(text.data(),head[3]);
        const auto parts=nlohmann::json::parse(text).at("bufferViews");
        std::vector<uint8_t>* targets[]{&m->vertices,&m->indices,&m->image};
        for (size_t i=0;i<3;++i) {
            targets[i]->resize(parts.at(i).at("byteLength").get<size_t>());
            in.seekg(std::streamoff(28+head[3]+parts[i].value("byteOffset",size_t(0))));
            in.read(reinterpret_cast<char*>(targets[i]->data()),std::streamsize(targets[i]->size()));
        }
        m->kind=2;
    } else {
        auto preview=loadPreview(done==5?run/"mesh/mesh.ply":done==4?run/"dense/dense.ply":run/"poses/sparse.ply");
        // The camera looks along Z with Y down, OpenGL the other way.
        for (auto& v:preview.vertices) { v.y=-v.y;v.z=-v.z; }
        m->vertices=bytes(preview.vertices);
        m->indices=bytes(preview.triangles);
        m->kind=done==5;
    }
    centre(*m,m->kind==2?32:16);
    lighten(*m,m->kind==2?32:16);
    return m;
}

std::string text(JNIEnv* env,jstring value) {
    const char* raw=env->GetStringUTFChars(value,nullptr);
    std::string out(raw);
    env->ReleaseStringUTFChars(value,raw);
    return out;
}
std::vector<std::string> texts(JNIEnv* env,jobjectArray values) {
    std::vector<std::string> list;
    for (jsize i=0;i<env->GetArrayLength(values);++i) {
        const auto value=static_cast<jstring>(env->GetObjectArrayElement(values,i));
        list.push_back(text(env,value));
        env->DeleteLocalRef(value);
    }
    return list;
}
void prepare(JNIEnv* env,jstring temp,jstring language) {
    packed=0;
    setenv("TMPDIR",text(env,temp).c_str(),1);
    desktop::activeLanguage=desktop::findLanguage(text(env,language));
}
void raise(JNIEnv* env,const char* message) { env->ThrowNew(env->FindClass("java/lang/RuntimeException"),message); }
void report(const char* message) {
    std::lock_guard lock(guard);
    failure=message;
}
bool busy() { return stage>0 && stage<ready; }
bool current(const std::string& run) {
    std::lock_guard lock(guard);
    return place==run;
}
jobject buffer(JNIEnv* env,std::vector<uint8_t>& data) { return env->NewDirectByteBuffer(data.data(),jlong(data.size())); }
Model& model(jlong handle) { return *reinterpret_cast<Model*>(handle); }

// One picture of the camera with the position of the phone.
struct Eye {
    int width,height;
    double focal; // in widths of the upright picture; it arrives in widths of the sensor
    std::vector<uint8_t> upright;
    std::array<double,9> phone;
    Eye(JNIEnv* env,jobject luma,int w,int h,int stride,int turn,float f,jfloatArray rotation) {
        const auto* source=static_cast<const uint8_t*>(env->GetDirectBufferAddress(luma));
        const bool side=turn==90 || turn==270;
        width=side?h:w;height=side?w:h;
        focal=double(f)*w/width;
        upright.resize(size_t(width)*size_t(height));
        for (int v=0;v<height;++v) for (int u=0;u<width;++u) {
            const int row=turn==90?h-1-u:turn==270?u:turn==180?h-1-v:v,column=turn==90?v:turn==270?w-1-v:turn==180?w-1-u:u;
            upright[size_t(v)*size_t(width)+size_t(u)]=source[size_t(row)*size_t(stride)+size_t(column)];
        }
        float r[9];
        env->GetFloatArrayRegion(rotation,0,9,r);
        std::copy(r,r+9,phone.begin());
    }
};
}

extern "C" {
JNIEXPORT jint JNICALL Java_org_uowrum_app_Core_packed(JNIEnv*,jclass) { return packed; }
JNIEXPORT void JNICALL Java_org_uowrum_app_Core_pack(JNIEnv* env,jclass,jstring photos,jstring work,jboolean table,jobjectArray excluded,
                                                     jstring target,jstring temp,jstring language) {
    try {
        prepare(env,temp,language);
        exchange::pack(text(env,photos),text(env,work),table,texts(env,excluded),text(env,target),Progress{[](double p){packed=int(100*p);}});
    } catch (const std::exception& e) { raise(env,e.what()); }
}
JNIEXPORT jobjectArray JNICALL Java_org_uowrum_app_Core_unpack(JNIEnv* env,jclass,jstring source,jstring photos,jstring work,jstring temp,jstring language) {
    try {
        prepare(env,temp,language);
        const auto result=exchange::unpack(text(env,source),text(env,photos),text(env,work),Progress{[](double p){packed=int(100*p);}});
        const auto list=env->NewObjectArray(jsize(2+result.excluded.size()),env->FindClass("java/lang/String"),nullptr);
        const auto put=[&](jsize i,const std::string& s) {
            const auto value=env->NewStringUTF(s.c_str());
            env->SetObjectArrayElement(list,i,value);
            env->DeleteLocalRef(value);
        };
        put(0,result.name);
        put(1,result.table?"turntable":"object");
        for (size_t i=0;i<result.excluded.size();++i) put(jsize(2+i),result.excluded[i]);
        return list;
    } catch (const std::exception& e) { raise(env,e.what());return nullptr; }
}
JNIEXPORT void JNICALL Java_org_uowrum_app_Core_start(JNIEnv* env,jclass,jstring photos,jstring work,jstring temp,jboolean fresh,jboolean table,jobjectArray excluded) {
    if (busy()) return;
    auto without=texts(env,excluded);
    setenv("TMPDIR",text(env,temp).c_str(),1);
    {
        std::lock_guard lock(guard);
        place=text(env,work);
    }
    fraction=0;
    began=now();
    stage=1;
    std::thread([photos=fs::path(text(env,photos)),run=fs::path(text(env,work)),fresh=bool(fresh),table=bool(table),without=std::move(without)] {
        // All worker threads inherit this. Otherwise they take every core and the screen stops responding.
        setpriority(PRIO_PROCESS,id_t(gettid()),10);
        try {
            reconstruct(photos,run,fresh,table,without);
            stage=ready;
        } catch (const std::exception& e) {
            report(e.what());
            stage=failed;
        }
    }).detach();
}
JNIEXPORT jint JNICALL Java_org_uowrum_app_Core_stage(JNIEnv*,jclass) { return stage; }
JNIEXPORT jboolean JNICALL Java_org_uowrum_app_Core_current(JNIEnv* env,jclass,jstring work) { return ::current(text(env,work)); }
JNIEXPORT jint JNICALL Java_org_uowrum_app_Core_percent(JNIEnv*,jclass) { return jint(100*fraction); }
JNIEXPORT jstring JNICALL Java_org_uowrum_app_Core_error(JNIEnv* env,jclass) {
    std::lock_guard lock(guard);
    return env->NewStringUTF(failure.c_str());
}
JNIEXPORT jintArray JNICALL Java_org_uowrum_app_Core_seconds(JNIEnv* env,jclass,jstring work) {
    const fs::path run(text(env,work));
    const int current=stage;
    const bool working=current>0 && current<ready && ::current(run.string());
    std::vector<jint> list;
    for (int k=1,n=working?current-1:completed(run);k<=n;++k) {
        jint seconds=0;
        std::ifstream(marker(run,k))>>seconds;
        list.push_back(seconds);
    }
    if (working) list.push_back(jint(now()-began));
    const auto out=env->NewIntArray(jsize(list.size()));
    env->SetIntArrayRegion(out,0,jsize(list.size()),list.data());
    return out;
}
JNIEXPORT jlong JNICALL Java_org_uowrum_app_Core_load(JNIEnv* env,jclass,jstring work) {
    try {
        return reinterpret_cast<jlong>(newest(text(env,work)).release());
    } catch (const std::exception& e) {
        report(e.what());
        return 0;
    }
}
JNIEXPORT jobject JNICALL Java_org_uowrum_app_Core_vertices(JNIEnv* env,jclass,jlong m) { return buffer(env,model(m).vertices); }
JNIEXPORT jobject JNICALL Java_org_uowrum_app_Core_indices(JNIEnv* env,jclass,jlong m) { return buffer(env,model(m).indices); }
JNIEXPORT jobject JNICALL Java_org_uowrum_app_Core_image(JNIEnv* env,jclass,jlong m) { return buffer(env,model(m).image); }
JNIEXPORT jfloatArray JNICALL Java_org_uowrum_app_Core_frame(JNIEnv* env,jclass,jlong m) {
    const auto out=env->NewFloatArray(4);
    env->SetFloatArrayRegion(out,0,4,model(m).frame.data());
    return out;
}
JNIEXPORT jint JNICALL Java_org_uowrum_app_Core_kind(JNIEnv*,jclass,jlong m) { return model(m).kind; }
JNIEXPORT void JNICALL Java_org_uowrum_app_Core_free(JNIEnv*,jclass,jlong m) { delete &model(m); }

JNIEXPORT jlong JNICALL Java_org_uowrum_app_Core_tracker(JNIEnv*,jclass) { return reinterpret_cast<jlong>(new Tracker); }
JNIEXPORT void JNICALL Java_org_uowrum_app_Core_forget(JNIEnv*,jclass,jlong t) { delete reinterpret_cast<Tracker*>(t); }
JNIEXPORT jfloatArray JNICALL Java_org_uowrum_app_Core_track(JNIEnv* env,jclass,jlong t,jobject luma,jint w,jint h,jint stride,jint turn,
                                                              jfloat focal,jfloatArray rotation,jboolean aim,jfloat x,jfloat y) {
    const Eye eye(env,luma,w,h,stride,turn,focal,rotation);
    const int width=eye.width,height=eye.height;
    const double f=eye.focal;
    TrackState s;
    try {
        s=reinterpret_cast<Tracker*>(t)->frame(eye.upright.data(),width,height,f,eye.phone,aim,x,y);
    } catch (const std::exception& e) {
        report(e.what());
    }
    // As in OpenGL: Y is up, the matrix goes by columns.
    std::array<float,24> out{float(s.aimed),float(s.tracking),float(s.camera[0]),float(s.camera[2]),float(-s.camera[1]),
                             float(s.target[0]),float(s.target[2]),float(-s.target[1])};
    const double scale[3]{2*f,-2*f*width/height,1};
    for (size_t k=0;k<3;++k) {
        const size_t row=k==2?3:k;
        const double x=s.rotation[k],y=s.rotation[3+k],z=s.rotation[6+k];
        out[8+row]=float(scale[k]*x);
        out[12+row]=float(scale[k]*z);
        out[16+row]=float(-scale[k]*y);
        out[20+row]=float(-scale[k]*(x*s.camera[0]+y*s.camera[1]+z*s.camera[2]));
    }
    const auto array=env->NewFloatArray(24);
    env->SetFloatArrayRegion(array,0,24,out.data());
    return array;
}

JNIEXPORT jfloatArray JNICALL Java_org_uowrum_app_Core_outline(JNIEnv* env,jclass,jintArray argb,jint w,jint h,jfloatArray path) {
    std::vector<jint> pixels(size_t(env->GetArrayLength(argb)));
    env->GetIntArrayRegion(argb,0,jsize(pixels.size()),pixels.data());
    std::vector<uint8_t> rgb;
    for (jint p:pixels) for (int shift:{16,8,0}) rgb.push_back(uint8_t(p>>shift));
    std::vector<Spot> line(size_t(env->GetArrayLength(path)/2)),found;
    env->GetFloatArrayRegion(path,0,jsize(2*line.size()),reinterpret_cast<jfloat*>(line.data()));
    try {
        found=outlineObject(rgb.data(),w,h,line);
    } catch (const std::exception& e) {
        report(e.what());
    }
    const auto array=env->NewFloatArray(jsize(2*found.size()));
    env->SetFloatArrayRegion(array,0,jsize(2*found.size()),reinterpret_cast<const jfloat*>(found.data()));
    return array;
}

JNIEXPORT jlong JNICALL Java_org_uowrum_app_Core_spinner(JNIEnv*,jclass) { return reinterpret_cast<jlong>(new Spinner); }
JNIEXPORT void JNICALL Java_org_uowrum_app_Core_halt(JNIEnv*,jclass,jlong s) { delete reinterpret_cast<Spinner*>(s); }
JNIEXPORT jfloatArray JNICALL Java_org_uowrum_app_Core_spin(JNIEnv* env,jclass,jlong handle,jobject luma,jint w,jint h,jint stride,jint turn,
                                                             jfloat focal,jfloatArray rotation) {
    const Eye eye(env,luma,w,h,stride,turn,focal,rotation);
    SpinState s;
    try {
        s=reinterpret_cast<Spinner*>(handle)->frame(eye.upright.data(),eye.width,eye.height,eye.focal,eye.phone);
    } catch (const std::exception& e) {
        report(e.what());
    }
    const float out[5]{float(s.started),float(s.tracking),float(s.full),float(s.angle),float(s.shift)};
    const auto array=env->NewFloatArray(5);
    env->SetFloatArrayRegion(array,0,5,out);
    return array;
}
}
