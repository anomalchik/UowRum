#include <uowrum/gpu.hpp>
#include <uowrum/gpu_match.hpp>
#include <volk.h>
#include "mask_spv.h"
#include "knn_spv.h"
#include "depth_spv.h"
#include "gaps_spv.h"
#include "preview_spv.h"
#include <bit>
#include <uowrum/depth.hpp>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <mutex>
#include <memory>
#include <stdexcept>
#include <vector>

namespace ur {
namespace {
std::mutex dispatchGuard;
void check(VkResult result, const char* operation) {
    if (result!=VK_SUCCESS)
        throw std::runtime_error(std::string(operation)+" failed: VkResult "+std::to_string(result));
}
#define VK_CHECK(expr) check((expr), #expr)

template<class T> T info(VkStructureType type) {
    T result{};
    result.sType=type;
    return result;
}

struct Context {
    VkInstance instance{};
    VkDevice device{};
    VkQueue queue{};
    VkDeviceMemory memory{};
    VkBuffer buffer{};
    VkDescriptorSetLayout bindings{};
    VkPipelineLayout layout{};
    VkShaderModule shader{};
    VkPipeline pipeline{};
    VkDescriptorPool descriptors{};
    VkCommandPool commands{};
    VkCommandBuffer cmd{};
    VkDescriptorSet set{};
    uint32_t family{};
    VkPhysicalDevice physical{};
    VkPhysicalDeviceMemoryProperties heaps{};
    void* mapped{};

    Context()=default;
    Context(const Context&)=delete;
    Context& operator=(const Context&)=delete;
    ~Context() {
        if (device) {
            vkDeviceWaitIdle(device);
            if (mapped) vkUnmapMemory(device,memory);
            vkDestroyCommandPool(device,commands,nullptr);
            vkDestroyDescriptorPool(device,descriptors,nullptr);
            vkDestroyPipeline(device,pipeline,nullptr);
            vkDestroyShaderModule(device,shader,nullptr);
            vkDestroyPipelineLayout(device,layout,nullptr);
            vkDestroyDescriptorSetLayout(device,bindings,nullptr);
            vkDestroyBuffer(device,buffer,nullptr);
            vkFreeMemory(device,memory,nullptr);
            vkDestroyDevice(device,nullptr);
        }
        if (instance) vkDestroyInstance(instance,nullptr);
    }

    DeviceInfo init(size_t bytes) {
        VK_CHECK(volkInitialize());
        auto app=info<VkApplicationInfo>(VK_STRUCTURE_TYPE_APPLICATION_INFO);
        app.apiVersion=VK_API_VERSION_1_1;
        app.pApplicationName="UowRum";
        auto create=info<VkInstanceCreateInfo>(VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO);
        create.pApplicationInfo=&app;
        VK_CHECK(vkCreateInstance(&create,nullptr,&instance));
        volkLoadInstanceOnly(instance);
        uint32_t n=0;
        VK_CHECK(vkEnumeratePhysicalDevices(instance,&n,nullptr));
        std::vector<VkPhysicalDevice> devices(n);
        if (n) VK_CHECK(vkEnumeratePhysicalDevices(instance,&n,devices.data()));
        VkPhysicalDeviceProperties selected{};
        int best=0;
        for (auto gpu : devices) {
            VkPhysicalDeviceProperties p{};
            vkGetPhysicalDeviceProperties(gpu,&p);
            if (p.apiVersion<VK_API_VERSION_1_1 || p.limits.maxStorageBufferRange<bytes ||
                p.deviceType==VK_PHYSICAL_DEVICE_TYPE_CPU) continue;
            uint32_t count=0;
            vkGetPhysicalDeviceQueueFamilyProperties(gpu,&count,nullptr);
            std::vector<VkQueueFamilyProperties> queues(count);
            vkGetPhysicalDeviceQueueFamilyProperties(gpu,&count,queues.data());
            int score=p.deviceType==VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 2 : 1;
            for (uint32_t i=0;i<count && score>best;++i) {
                if (!(queues[i].queueFlags & VK_QUEUE_COMPUTE_BIT)) continue;
                physical=gpu;
                family=i;
                selected=p;
                best=score;
            }
        }
        if (!physical) throw std::runtime_error("No Vulkan 1.1 compute GPU with sufficient storage range");
        float priority=1.f;
        auto q=info<VkDeviceQueueCreateInfo>(VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO);
        q.queueFamilyIndex=family;
        q.queueCount=1;
        q.pQueuePriorities=&priority;
        auto dev=info<VkDeviceCreateInfo>(VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO);
        dev.queueCreateInfoCount=1;
        dev.pQueueCreateInfos=&q;
        VK_CHECK(vkCreateDevice(physical,&dev,nullptr,&device));
        volkLoadDevice(device);
        vkGetDeviceQueue(device,family,0,&queue);
        vkGetPhysicalDeviceMemoryProperties(physical,&heaps);
        uint64_t local=0;
        for (uint32_t i=0;i<heaps.memoryHeapCount;++i)
            if (heaps.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
                local+=heaps.memoryHeaps[i].size;
        const auto ver=selected.apiVersion;
        return {selected.deviceName,std::to_string(VK_VERSION_MAJOR(ver))+"."+
                std::to_string(VK_VERSION_MINOR(ver))+"."+std::to_string(VK_VERSION_PATCH(ver)),
                local,selected.limits.maxStorageBufferRange};
    }

    void allocate(size_t bytes,bool preferLocal=false) {
        auto b=info<VkBufferCreateInfo>(VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO);
        b.size=bytes;
        b.usage=VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
        VK_CHECK(vkCreateBuffer(device,&b,nullptr,&buffer));
        VkMemoryRequirements req{};
        vkGetBufferMemoryRequirements(device,buffer,&req);
        auto alloc=info<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        alloc.allocationSize=req.size;
        constexpr auto required=VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
        bool found=false;
        for (uint32_t i=0;i<heaps.memoryTypeCount;++i) {
            auto flags=heaps.memoryTypes[i].propertyFlags;
            if (!(req.memoryTypeBits & (1u<<i)) || (flags & required)!=required) continue;
            alloc.memoryTypeIndex=i;
            found=true;
            if (flags & (preferLocal ? VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT : VK_MEMORY_PROPERTY_HOST_CACHED_BIT)) break;
        }
        if (!found) throw std::runtime_error("No host-coherent storage memory");
        VK_CHECK(vkAllocateMemory(device,&alloc,nullptr,&memory));
        VK_CHECK(vkBindBufferMemory(device,buffer,memory,0));
        VK_CHECK(vkMapMemory(device,memory,0,bytes,0,&mapped));
    }

    void buildPipeline(std::span<const uint32_t> code) {
        VkDescriptorSetLayoutBinding binding{0,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,
                                             VK_SHADER_STAGE_COMPUTE_BIT,nullptr};
        auto d=info<VkDescriptorSetLayoutCreateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO);
        d.bindingCount=1;
        d.pBindings=&binding;
        VK_CHECK(vkCreateDescriptorSetLayout(device,&d,nullptr,&bindings));
        VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT,0,8};
        auto l=info<VkPipelineLayoutCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO);
        l.setLayoutCount=1;
        l.pSetLayouts=&bindings;
        l.pushConstantRangeCount=1;
        l.pPushConstantRanges=&range;
        VK_CHECK(vkCreatePipelineLayout(device,&l,nullptr,&layout));
        auto s=info<VkShaderModuleCreateInfo>(VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO);
        s.codeSize=code.size_bytes();
        s.pCode=code.data();
        VK_CHECK(vkCreateShaderModule(device,&s,nullptr,&shader));
        auto c=info<VkComputePipelineCreateInfo>(VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO);
        c.layout=layout;
        c.stage.sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        c.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;
        c.stage.module=shader;
        c.stage.pName="main";
        VK_CHECK(vkCreateComputePipelines(device,VK_NULL_HANDLE,1,&c,nullptr,&pipeline));

        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1};
        auto pool=info<VkDescriptorPoolCreateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO);
        pool.maxSets=1;
        pool.poolSizeCount=1;
        pool.pPoolSizes=&size;
        VK_CHECK(vkCreateDescriptorPool(device,&pool,nullptr,&descriptors));
        auto a=info<VkDescriptorSetAllocateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO);
        a.descriptorPool=descriptors;
        a.descriptorSetCount=1;
        a.pSetLayouts=&bindings;
        VK_CHECK(vkAllocateDescriptorSets(device,&a,&set));
        VkDescriptorBufferInfo buf{buffer,0,VK_WHOLE_SIZE};
        auto write=info<VkWriteDescriptorSet>(VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET);
        write.dstSet=set;
        write.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        write.descriptorCount=1;
        write.pBufferInfo=&buf;
        vkUpdateDescriptorSets(device,1,&write,0,nullptr);
    }

    void createCommands() {
        auto pool=info<VkCommandPoolCreateInfo>(VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO);
        pool.queueFamilyIndex=family;
        VK_CHECK(vkCreateCommandPool(device,&pool,nullptr,&commands));
        auto a=info<VkCommandBufferAllocateInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO);
        a.commandPool=commands;
        a.commandBufferCount=1;
        VK_CHECK(vkAllocateCommandBuffers(device,&a,&cmd));
    }

    void run(uint32_t arg0, uint32_t arg1, uint32_t x, uint32_t y=1) {
        VK_CHECK(vkResetCommandPool(device,commands,0));
        auto begin=info<VkCommandBufferBeginInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO);
        begin.flags=VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        VK_CHECK(vkBeginCommandBuffer(cmd,&begin));
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipeline);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,layout,0,1,&set,0,nullptr);
        uint32_t params[]{arg0,arg1};
        vkCmdPushConstants(cmd,layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(params),params);
        vkCmdDispatch(cmd,x,y,1);
        auto barrier=info<VkMemoryBarrier>(VK_STRUCTURE_TYPE_MEMORY_BARRIER);
        barrier.srcAccessMask=VK_ACCESS_SHADER_WRITE_BIT;
        barrier.dstAccessMask=VK_ACCESS_HOST_READ_BIT|VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                             VK_PIPELINE_STAGE_HOST_BIT|VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                             0,1,&barrier,0,nullptr,0,nullptr);
        VK_CHECK(vkEndCommandBuffer(cmd));
        auto submit=info<VkSubmitInfo>(VK_STRUCTURE_TYPE_SUBMIT_INFO);
        submit.commandBufferCount=1;
        submit.pCommandBuffers=&cmd;
        VK_CHECK(vkQueueSubmit(queue,1,&submit,VK_NULL_HANDLE));
        VK_CHECK(vkQueueWaitIdle(queue));
    }
};
}

std::vector<uint32_t> renderPreview(const PreviewMesh& mesh,uint32_t w,uint32_t h,
                                    float yaw,float pitch,float zoom,bool shaded,bool points,float dx,float dy) {
    const size_t n=mesh.vertices.size(),m=mesh.triangles.size();
    if (!n || n>2000000 || m>3000000 || !w || !h || w>2048 || h>2048 ||
        !std::isfinite(yaw) || !std::isfinite(pitch) || !std::isfinite(dx) || !std::isfinite(dy) || !(zoom>0 && zoom<=(points?64:5)))
        throw std::invalid_argument("Invalid preview dimensions");
    for (auto f:mesh.triangles) for (auto i:f) if (i>=n) throw std::invalid_argument("Bad preview index");
    for (auto p:mesh.vertices) if (!(p.x*p.x+p.y*p.y+p.z*p.z<=1.01f))
        throw std::runtime_error("Expected normalized preview coordinates");
    static_assert(sizeof(PreviewVertex)==16);
    const auto side=mesh.side;
    if (side && (side>4096 || mesh.uv.size()!=n || mesh.texture.size()!=size_t(side)*side))
        throw std::invalid_argument("Invalid preview atlas");
    const size_t offset=12+4*n+3*m,bytes=4*(offset+w*h+(side?2*n+side*side:0));
    std::lock_guard lock(dispatchGuard);
    // Other compute stages also use volk's global dispatch table. Rebind
    // under dispatchGuard before reuse and before destroying a cached device.
    struct Cache {
        size_t capacity{};
        std::unique_ptr<Context> context;
        void bind() const {
            if (!context) return;
            volkLoadInstanceOnly(context->instance);
            volkLoadDevice(context->device);
        }
        ~Cache() { bind(); }
    };
    static Cache cache;
    cache.bind();
    if (!cache.context || cache.capacity<bytes) {
        cache.context.reset();
        auto next=std::make_unique<Context>();
        next->init(bytes); next->allocate(bytes); next->buildPipeline(preview_spv); next->createCommands();
        cache.context=std::move(next);
        cache.capacity=bytes;
    }
    auto& ctx=*cache.context;
    auto buf=static_cast<uint32_t*>(ctx.mapped);
    buf[0]=uint32_t(n); buf[1]=uint32_t(m); buf[2]=shaded; buf[3]=points || !m;
    float view[]{std::cos(yaw),std::sin(yaw),std::cos(pitch),std::sin(pitch),zoom*.47f*std::min(w,h),dx,dy};
    std::memcpy(buf+4,view,sizeof(view));
    buf[11]=side;
    std::memcpy(buf+12,mesh.vertices.data(),16*n);
    if (m) std::memcpy(buf+12+4*n,mesh.triangles.data(),12*m);
    if (side) {
        std::memcpy(buf+offset+w*h,mesh.uv.data(),8*n);
        std::memcpy(buf+offset+w*h+2*n,mesh.texture.data(),4*side*side);
    }
    std::fill_n(buf+offset,w*h,0u);
    ctx.run(w,h,uint32_t(((buf[3]?n:m)+63)/64));
    // The mapped allocation can be write-combined VRAM. Copy linearly
    // before unpacking RGB565 rather than reading it one word at a time.
    std::vector<uint32_t> result(w*h);
    std::memcpy(result.data(),buf+offset,result.size()*4);
    for (size_t i=0;i<result.size();++i) {
        auto p=result[i];
        if (p) result[i]=0xff000000u|((p&31)*255/31<<16)|(((p>>5)&63)*255/63<<8)|(((p>>11)&31)*255/31);
    }
    return result;
}

DepthMap sweepGpu(Size size,std::span<const float> reference,std::span<const SweepSource> sources,
                  float nearZ,float farZ,std::span<const float> prior,float slantFocal,bool collectPeaks,float patchFocal,
                  bool shadows,uint32_t maxDispatchRows) {
    const auto [w,h]=size;
    if (maxDispatchRows<8 || maxDispatchRows%8)
        throw std::invalid_argument("Depth dispatch limit must be a positive multiple of eight rows");
    if (w<8 || h<8 || w>1600 || h>1600 || !(nearZ>0 && nearZ<farZ && std::isfinite(farZ)))
        throw std::invalid_argument("Invalid sweep dimensions or depth range");
    const auto n=w*h;
    if (reference.size()!=n || (!prior.empty() && prior.size()!=n) || sources.size()<2 || sources.size()>3 ||
        !(slantFocal>=0 && std::isfinite(slantFocal)) || !(patchFocal>=0 && std::isfinite(patchFocal)))
        throw std::invalid_argument("Invalid sweep inputs");
    constexpr size_t header=44;
    const size_t channels=(prior.empty()?6:7)+(patchFocal>0?2:0)+(collectPeaks?4:0);
    const size_t bytes=(header+channels*n)*sizeof(float);
    std::lock_guard lock(dispatchGuard);
    Context ctx;
    ctx.init(bytes);
    ctx.allocate(bytes,true);
    ctx.buildPipeline(depth_spv);
    ctx.createCommands();
    auto data=static_cast<float*>(ctx.mapped);
    data[0]=1.f/farZ;
    data[1]=(1.f/nearZ-data[0])/95.f;
    data[2]=float(sources.size());
    data[3]=prior.empty()?0.f:1.f;
    if (!(data[1]>0 && std::isfinite(data[1]))) throw std::invalid_argument("Invalid inverse depth");
    data[40]=slantFocal;
    data[41]=collectPeaks?1.f:0.f;
    data[42]=patchFocal;
    data[43]=shadows?1.f:0.f;
    std::copy(reference.begin(),reference.end(),data+header);
    if (!prior.empty()) std::copy(prior.begin(),prior.end(),data+header+6*n);
    for (size_t i=0;i<sources.size();++i) {
        const auto& s=sources[i];
        if (s.gray.size()!=n) throw std::invalid_argument("Invalid source size");
        std::copy(s.warp.begin(),s.warp.end(),data+4+i*12);
        std::copy(s.gray.begin(),s.gray.end(),data+header+(i+1)*n);
    }
    // Bound individual submissions even for unmasked images on slow GPUs.
    const uint32_t rows=std::min(prior.empty()?32u:8u,maxDispatchRows);
    for (uint32_t y=0;y<h;y+=rows) ctx.run(w,h|(y<<16),(w+7)/8,rows/8);
    // Upper 16 bits of width select the red/black half pass. Each half
    // reads only the opposite parity, including across dispatch boundaries.
    const auto patchRows=std::min(64u,maxDispatchRows);
    if (patchFocal>0) for (uint32_t pass=1;pass<=6;++pass)
        for (uint32_t y=0;y<h;y+=patchRows) ctx.run(w|(pass<<16),h|(y<<16),(w+7)/8,patchRows/8);
    const auto z=data+header+4*n;
    DepthMap result{{z,z+n},{z+n,z+2*n},{}};
    if (collectPeaks) {
        result.ambiguous.resize(n);
        static_assert(sizeof(std::array<float,4>)==4*sizeof(float));
        std::memcpy(result.ambiguous.data(),data+header+(channels-4)*n,4*n*sizeof(float));
    }
    return result;
}

std::vector<float> gapsGpu(Size size,float focal,const std::array<GapView,3>& views,
                           std::span<const std::array<float,3>> queries,bool shadows) {
    const auto [w,h]=size;
    if (w<13 || h<13 || uint64_t(w)*h>32000000 || queries.size()>2560000 ||
        !(focal>0 && std::isfinite(focal))) throw std::invalid_argument("Invalid gap dimensions");
    for (auto [x,y,z]:queries)
        if (!(x>=6 && y>=6 && x<w-6 && y<h-6 && z>0 && std::isfinite(z)))
            throw std::invalid_argument("Invalid gap query");
    for (const auto& view:views) if (view.pixels.size()!=w*h) throw std::invalid_argument("Invalid gap image");
    if (queries.empty()) return {};
    const uint32_t stride=(w*h+3)/4;
    constexpr size_t header=29;
    const size_t bytes=(header+3*stride+4*queries.size())*4;
    std::lock_guard lock(dispatchGuard);
    Context ctx;
    ctx.init(bytes);
    ctx.allocate(bytes,true);
    ctx.buildPipeline(gaps_spv);
    ctx.createCommands();
    auto data=static_cast<uint32_t*>(ctx.mapped);
    data[24]=w; data[25]=h; data[26]=stride; data[27]=std::bit_cast<uint32_t>(focal);
    data[28]=shadows;
    for (size_t i=0;i<3;++i) {
        if (i) std::memcpy(data+12*(i-1),views[i].warp.data(),48);
        std::memcpy(data+header+i*stride,views[i].pixels.data(),w*h);
    }
    auto items=data+header+3*stride;
    const auto n=uint32_t(queries.size());
    for (uint32_t i=0;i<n;++i) std::memcpy(items+4*i,queries[i].data(),12);
    for (uint32_t i=0;i<n;i+=2048) ctx.run(i,n,std::min(2048u,n-i));
    std::vector<float> result(n);
    for (uint32_t i=0;i<n;++i) result[i]=std::bit_cast<float>(items[4*i+3]);
    return result;
}

DeviceInfo applyMask(std::span<uint32_t> pixels,bool invert,uint32_t maxBufferBytes) {
    if (pixels.empty() || pixels.size()>64000000) throw std::invalid_argument("Invalid pixel count");
    if (maxBufferBytes<sizeof(uint32_t)) throw std::invalid_argument("Buffer cannot hold one pixel");
    // Volk global dispatch is serialized until the persistent GPU runtime is added.
    std::lock_guard lock(dispatchGuard);
    Context ctx;
    auto device=ctx.init(sizeof(uint32_t));
    const auto capacity=std::min(pixels.size(),std::min(maxBufferBytes,device.maxStorageBytes)/sizeof(uint32_t));
    ctx.allocate(capacity*sizeof(uint32_t));
    ctx.buildPipeline(mask_spv);
    ctx.createCommands();
    while (!pixels.empty()) {
        const auto block=pixels.first(std::min(pixels.size(),capacity));
        std::memcpy(ctx.mapped,block.data(),block.size_bytes());
        const uint32_t groups=(uint32_t(block.size())+127)/128;
        const uint32_t x=std::min(groups,1024u);
        ctx.run(uint32_t(block.size()),invert,x,(groups+x-1)/x);
        std::memcpy(block.data(),ctx.mapped,block.size_bytes());
        pixels=pixels.subspan(block.size());
    }
    return device;
}

namespace {
Neighbors nearest(Context& ctx,std::span<const Descriptor> a, std::span<const Descriptor> b) {
    static_assert(sizeof(Descriptor)==128 && sizeof(Nearest)==12);
    if (a.size()<2 || b.size()<2) return {};
    if (a.size()>8192 || b.size()>8192) throw std::invalid_argument("Descriptor limit exceeded");
    auto* data=static_cast<uint8_t*>(ctx.mapped);
    std::memcpy(data,a.data(),a.size_bytes());
    std::memcpy(data+a.size_bytes(),b.data(),b.size_bytes());
    ctx.run(uint32_t(a.size()),uint32_t(b.size()),uint32_t(a.size()+b.size()));
    Neighbors output;
    output.forward.resize(a.size());
    output.reverse.resize(b.size());
    const auto* results=data+a.size_bytes()+b.size_bytes();
    std::memcpy(output.forward.data(),results,a.size()*sizeof(Nearest));
    std::memcpy(output.reverse.data(),results+a.size()*sizeof(Nearest),b.size()*sizeof(Nearest));
    return output;
}

void initMatcher(Context& ctx) {
    constexpr auto bytes=2*8192*(sizeof(Descriptor)+sizeof(Nearest));
    ctx.init(bytes);
    ctx.allocate(bytes);
    ctx.buildPipeline(knn_spv);
    ctx.createCommands();
}
}

Neighbors nearestGpu(std::span<const Descriptor> a, std::span<const Descriptor> b) {
    if (a.size()<2 || b.size()<2) return {};
    std::lock_guard lock(dispatchGuard);
    Context ctx;
    initMatcher(ctx);
    return nearest(ctx,a,b);
}

void withMatcher(const std::function<void(const MatchFunction&)>& batch) {
    std::lock_guard lock(dispatchGuard);
    Context ctx;
    initMatcher(ctx);
    batch([&ctx](std::span<const Descriptor> a,std::span<const Descriptor> b) {
        return nearest(ctx,a,b);
    });
}
}
