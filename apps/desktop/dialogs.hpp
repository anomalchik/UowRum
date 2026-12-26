#pragma once
#include "document.hpp"
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#include <shobjidl.h>
#endif
namespace desktop {
inline std::vector<fs::path> choose(int command) {
#ifdef _WIN32
    if (command>=10) {
        IFileOpenDialog* dlg=nullptr;
        auto hr=CoCreateInstance(CLSID_FileOpenDialog,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&dlg));
        if (FAILED(hr)) throw std::runtime_error("Диалог папки недоступен");
        dlg->SetOptions(FOS_PICKFOLDERS|FOS_FORCEFILESYSTEM|FOS_PATHMUSTEXIST|FOS_NOCHANGEDIR);
        dlg->SetTitle(command==10?L"Выберите пустую папку проекта":command==11?L"Папка фотографий":L"Папка масок");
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
        d.lpstrFilter=command==1?L"Проект UowRum (project.json)\0*.json\0\0":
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
#endif
    return {};
}
inline Images review(Viewer& ui,Images original,const std::vector<fs::path>& selected={}) {
    auto action=ui.get_dialog();
    bool creating=action==1;
    auto p=creating?std::make_shared<Project>():std::make_shared<Project>(*original);
    if (creating) p->mode=ui.get_table_mode()?Mode::turntable:Mode::object;
    ScanOptions options;
    options.photos=pathOf(ui.get_folder());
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
