#pragma once
#include "document.hpp"
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#include <shobjidl.h>
#endif
namespace desktop {
inline fs::path saveDialog(const Document& doc) {
#ifdef _WIN32
    std::vector<wchar_t> name(32768);
    auto suggested=doc.name().wstring();
    if (!suggested.empty()) suggested+=L".uow";
    if (suggested.size()<name.size()) std::copy(suggested.begin(),suggested.end(),name.begin());
    OPENFILENAMEW d{};
    d.lStructSize=sizeof(d);d.hwndOwner=GetActiveWindow();
    d.lpstrTitle=L"Сохранить проект как";
    d.lpstrFilter=L"Проект UowRum (*.uow)\0*.uow\0\0";
    d.lpstrDefExt=L"uow";
    d.lpstrInitialDir=doc.location.empty()?nullptr:doc.location.c_str();
    d.lpstrFile=name.data();d.nMaxFile=DWORD(name.size());
    d.Flags=OFN_EXPLORER|OFN_OVERWRITEPROMPT|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR;
    if (GetSaveFileNameW(&d)) return name.data();
    if (CommDlgExtendedError()) throw std::runtime_error("Ошибка диалога сохранения");
    return {};
#else
    auto dialog=popen("zenity --file-selection --save --confirm-overwrite --file-filter='*.uow'","r");
    if (!dialog) throw std::runtime_error("Не удалось открыть диалог сохранения");
    std::string result;
    char buf[1024];
    while (fgets(buf,sizeof(buf),dialog)) result+=buf;
    int status=pclose(dialog);
    if (status==256) return {};
    if (status!=0) throw std::runtime_error("Для сохранения установите Zenity");
    if (!result.empty() && result.back()=='\n') result.pop_back();
    return pathFromUtf8(result);
#endif
}
inline std::vector<fs::path> choose(int command) {
#ifdef _WIN32
    if (command==8 || command>=10) {
        IFileOpenDialog* dlg=nullptr;
        auto hr=CoCreateInstance(CLSID_FileOpenDialog,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&dlg));
        if (FAILED(hr)) throw std::runtime_error("Диалог папки недоступен");
        dlg->SetOptions(FOS_PICKFOLDERS|FOS_FORCEFILESYSTEM|FOS_PATHMUSTEXIST|FOS_NOCHANGEDIR);
        dlg->SetTitle(command==8?L"Папка фотографий":L"Папка масок");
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
        d.lpstrFilter=command==1?L"Проекты UowRum (*.uow; project.json)\0*.uow;project.json\0\0":
                        command==7?L"Фотографии\0*.jpg;*.jpeg;*.png\0\0":L"Модель или облако\0*.ply;*.glb\0\0";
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
        if (auto code=CommDlgExtendedError()) throw std::runtime_error("Ошибка выбора файла: "+std::to_string(code));
    }
#else
    if (command==8 || command>=10) {
        auto dialog=popen("zenity --file-selection --directory","r");
        if (!dialog) throw std::runtime_error("Диалог папки недоступен");
        std::string result;
        char buf[1024];
        while (fgets(buf,sizeof(buf),dialog)) result+=buf;
        int status=pclose(dialog);
        if (status==256) return {};
        if (status!=0) throw std::runtime_error("Для выбора папки установите Zenity");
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
        if (!options.masks) throw std::runtime_error("Выберите папку масок");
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
        if (!matched) throw std::runtime_error("По шаблону не найдено ни одной маски");
    } else {
        if (selected.empty() && options.photos.empty()) throw std::runtime_error("Выберите папку фотографий");
        auto scan=selected.empty()?scanDirectory(options):scanPhotos(options,selected);
        for (auto& view:scan.views) {
            if (std::ranges::find(p->views,view.photo,&View::photo)!=p->views.end()) continue;
            if (!options.masks) view.mask.reset();
            if (view.mask) ++matched; else if (options.masks) ++missing;
            p->views.push_back(view);++added;
        }
        if (!added) throw std::runtime_error("Новых снимков нет");
        if (options.masks && !scan.warnings.empty()) throw std::runtime_error(scan.warnings.front());
    }
    ui.set_notice(Text("Новых фото: "+std::to_string(added)+"  ·  Масок: "+std::to_string(matched)+
        "  ·  Пропущено: "+std::to_string(missing)+"  ·  Заменить: "+std::to_string(replacing)));
    return p;
}
}
