#pragma once
#include "document.hpp"
#include "../common/packed.hpp"
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#include <shobjidl.h>
#endif
namespace app {
#ifdef _WIN32
inline std::wstring wide(S key) {return pathFromUtf8(tr(key)).wstring();}
inline std::wstring fileFilter(const std::wstring& name,const std::wstring& pattern) {
    return name+L'\0'+pattern+L'\0';
}
#endif
inline fs::path saveDialog(const Document& doc) {
#ifdef _WIN32
    std::vector<wchar_t> name(32768);
    auto suggested=doc.name().wstring();
    if (!suggested.empty()) suggested+=L".uow";
    if (suggested.size()<name.size()) std::copy(suggested.begin(),suggested.end(),name.begin());
    OPENFILENAMEW d{};
    d.lStructSize=sizeof(d);d.hwndOwner=GetActiveWindow();
    const auto title=wide(S::save_as),filter=fileFilter(L"UowRum (*.uow)",L"*.uow")+fileFilter(wide(S::packed_project)+L" (*.uowz)",L"*.uowz");
    d.lpstrTitle=title.c_str();
    d.lpstrFilter=filter.c_str();
    d.lpstrDefExt=L"uow";
    d.lpstrInitialDir=doc.location.empty()?nullptr:doc.location.c_str();
    d.lpstrFile=name.data();d.nMaxFile=DWORD(name.size());
    d.Flags=OFN_EXPLORER|OFN_OVERWRITEPROMPT|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR;
    if (GetSaveFileNameW(&d)) {
        fs::path chosen=name.data();
        if (d.nFilterIndex!=2 || isPackedProject(chosen)) return chosen;
        // The dialog has asked about another name.
        chosen.replace_extension(L".uowz");
        if (fs::exists(chosen) && MessageBoxW(d.hwndOwner,pathFromUtf8(tr(S::replace_file,utf8(chosen.filename()))).c_str(),
                                              title.c_str(),MB_YESNO|MB_ICONWARNING)!=IDYES) return {};
        return chosen;
    }
    if (CommDlgExtendedError()) throw std::runtime_error(tr(S::err_save_dialog));
    return {};
#else
    auto dialog=popen("zenity --file-selection --save --confirm-overwrite --file-filter='*.uow *.uowz'","r");
    if (!dialog) throw std::runtime_error(tr(S::err_save_dialog));
    std::string result;
    char buf[1024];
    while (fgets(buf,sizeof(buf),dialog)) result+=buf;
    int status=pclose(dialog);
    if (status==256) return {};
    if (status!=0) throw std::runtime_error(tr(S::err_zenity));
    if (!result.empty() && result.back()=='\n') result.pop_back();
    return pathFromUtf8(result);
#endif
}
inline std::vector<fs::path> choose(int command) {
#ifdef _WIN32
    if (command==8 || command==12) {
        IFileOpenDialog* dlg=nullptr;
        auto hr=CoCreateInstance(CLSID_FileOpenDialog,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&dlg));
        if (FAILED(hr)) throw std::runtime_error(tr(S::err_folder_dialog));
        dlg->SetOptions(FOS_PICKFOLDERS|FOS_FORCEFILESYSTEM|FOS_PATHMUSTEXIST|FOS_NOCHANGEDIR);
        dlg->SetTitle(wide(command==8?S::photo_folder:S::mask_folder).c_str());
        IShellItem* item=nullptr;
        fs::path result;
        if (SUCCEEDED(dlg->Show(GetActiveWindow())) && SUCCEEDED(dlg->GetResult(&item))) {
            PWSTR path=nullptr;
            if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH,&path))) {
                result=path;CoTaskMemFree(path);
            }
            item->Release();
        }
        dlg->Release();
        if (!result.empty()) return {result};
    } else {
        std::vector<wchar_t> buf(65536);
        OPENFILENAMEW d{};
        d.lStructSize=sizeof(d);d.hwndOwner=GetActiveWindow();
        d.lpstrFile=buf.data();d.nMaxFile=DWORD(buf.size());
        const auto filter=command==51?fileFilter(wide(S::network_file)+L" (*.uwm)",L"*.uwm"):command==1?fileFilter(L"UowRum (*.uow; *.uowz; project.json)",L"*.uow;*.uowz;project.json"):
            command==7 || command==15?fileFilter(wide(S::shots),L"*.jpg;*.jpeg;*.png"):fileFilter(wide(S::model_or_cloud),L"*.ply;*.glb");
        const auto title=command==51?wide(S::network_file):std::wstring{};
        if (!title.empty()) d.lpstrTitle=title.c_str();
        d.lpstrFilter=filter.c_str();
        d.Flags=OFN_EXPLORER|OFN_FILEMUSTEXIST|OFN_NOCHANGEDIR|OFN_PATHMUSTEXIST;
        if (command==7) d.Flags|=OFN_ALLOWMULTISELECT;
        if (GetOpenFileNameW(&d)) {
            fs::path dir=buf.data();
            auto next=buf.data()+wcslen(buf.data())+1;
            if (!*next || command!=7) return {dir};
            std::vector<fs::path> files;
            for (;*next;next+=wcslen(next)+1) files.push_back(dir/next);
            return files;
        }
        if (auto code=CommDlgExtendedError()) throw std::runtime_error(tr(S::err_file_dialog,code));
    }
#else
    if (command==8 || command==12) {
        auto dialog=popen("zenity --file-selection --directory","r");
        if (!dialog) throw std::runtime_error(tr(S::err_folder_dialog));
        std::string result;
        char buf[1024];
        while (fgets(buf,sizeof(buf),dialog)) result+=buf;
        int status=pclose(dialog);
        if (status==256) return {};
        if (status!=0) throw std::runtime_error(tr(S::err_zenity));
        if (!result.empty() && result.back()=='\n') result.pop_back();
        if (!result.empty()) return {pathFromUtf8(result)};
    }
#endif
    return {};
}
inline Images review(Viewer& ui,Images original,const std::vector<fs::path>& selected={},const fs::path& folder={}) {
    auto action=ui.get_dialog();
    auto p=std::make_shared<Project>(*original);
    ScanOptions options;
    options.photos=folder;
    options.pattern=str(ui.get_pattern());
    if (!str(ui.get_masks_dir()).empty()) options.masks=pathOf(ui.get_masks_dir());
    size_t added=0,matched=0,missing=0,replacing=0;
    if (action==3) {
        if (!options.masks) throw std::runtime_error(tr(S::err_mask_folder));
        std::vector<fs::path> photos,masks;
        for (auto& v:p->views) photos.push_back(v.photo);
        for (auto& e:fs::directory_iterator(*options.masks)) if (e.is_regular_file()) masks.push_back(e.path());
        auto scan=matchFiles(options,photos,masks);
        for (auto& v:p->views) {
            auto it=std::ranges::find(scan.views,v.photo,&View::photo);
            if (it==scan.views.end() || !it->mask) {++missing;continue;}
            replacing+=v.mask.has_value();
            v.mask=it->mask;
            loadMask(v);++matched;
        }
        if (!matched) throw std::runtime_error(tr(S::err_no_masks));
    } else {
        if (selected.empty() && options.photos.empty()) throw std::runtime_error(tr(S::err_photo_folder));
        auto scan=selected.empty()?scanDirectory(options):scanPhotos(options,selected);
        for (auto& view:scan.views) {
            if (std::ranges::find(p->views,view.photo,&View::photo)!=p->views.end()) continue;
            if (!options.masks) view.mask.reset();
            if (view.mask) ++matched; else if (options.masks) ++missing;
            p->views.push_back(view);++added;
        }
        if (!added) throw std::runtime_error(tr(S::err_no_new_shots));
        if (options.masks && !scan.warnings.empty()) throw std::runtime_error(scan.warnings.front());
    }
    ui.set_notice(Text(tr(S::import_report,added,matched,missing,replacing)));
    return p;
}
}
