// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "product.h"

// Only interactive launches participate. CLI jobs and offline viewers must
// never claim the desktop window or start a second camera session.
namespace desktop {
inline constexpr wchar_t windowClass[]=L"ScanFoundry.Desktop";
inline constexpr wchar_t title[]=L"" SF_NAME "   /   INSPIRE 2   /   Build " SF_BUILD;
inline constexpr char identity[]="\"app\":\"" SF_NAME "\",\"build\":\"" SF_BUILD "\"";

enum class Action:ULONG_PTR { Focus=0x53460001,Calibrate,View,Preview };
enum class Reply:LRESULT { Invalid=0,Accepted,Busy,Unsaved,OtherBuild,Unresponsive };

struct Request {
    Action action=Action::Focus;
    fs::path file;
    bool valid()const{
        if(action==Action::Focus||action==Action::Calibrate)return file.empty();
        if(action!=Action::View&&action!=Action::Preview)return false;
        const auto& path=file.native();
        if(path.size()<4||path.size()>=32768||!file.is_absolute()||
           path[1]!=L':'||path.find(L':',2)!=wstring::npos||path.find(L'\0')!=wstring::npos)return false;
        auto ext=file.extension();
        if(ext==L".npz")return true;
        if(ext==L".ply")return action==Action::View;
        auto name=file.filename().native();
        return name.size()>10&&name.compare(name.size()-10,10,L"_views.bin")==0;
    }
    static Request view(fs::path path,bool preview){
        Request r{preview?Action::Preview:Action::View,fs::absolute(path).lexically_normal()};
        if(!r.valid())throw runtime_error("Choose a local NPZ, PLY or _views.bin recording. Mesh preview requires a recording.");
        if(!fs::is_regular_file(r.file))throw runtime_error("Scan file not found.");
        return r;
    }
    // Copy the bounded UTF-16 string before returning to the sender.
    static optional<Request> read(const COPYDATASTRUCT* data){
        if(!data||!data->lpData||data->cbData<sizeof(wchar_t)||data->cbData>32768*sizeof(wchar_t)||
           data->cbData%sizeof(wchar_t))return {};
        wstring s(static_cast<const wchar_t*>(data->lpData),data->cbData/sizeof(wchar_t));
        if(s.back()!=L'\0')return {};
        s.pop_back();
        Request r{Action(data->dwData),fs::path(s)};
        if(!r.valid())return {};
        return r;
    }
};

// Serialize only discovery and window creation. A crash releases the
// mutex, and an existing window handles requests without holding the lock.
struct Startup {
    HANDLE lock=nullptr;
    Startup()=default;
    Startup(const Startup&)=delete;
    Startup& operator=(const Startup&)=delete;
    HWND acquire(const wstring& name){
        lock=CreateMutexW(nullptr,FALSE,(L"Local\\"+name).c_str());
        if(!lock)throw runtime_error("Cannot check for an open " SF_NAME " window.");
        auto result=WaitForSingleObject(lock,8000);
        if(result!=WAIT_OBJECT_0&&result!=WAIT_ABANDONED){
            CloseHandle(lock);lock=nullptr;
            throw runtime_error(SF_NAME " is still starting. Try again shortly.");
        }
        HWND previous=FindWindowW(name.c_str(),nullptr);
        if(previous)release();
        return previous;
    }
    void release(){
        if(lock){ReleaseMutex(lock);CloseHandle(lock);lock=nullptr;}
    }
    ~Startup(){release();}
};

inline void focus(HWND win){
    if(IsIconic(win))ShowWindowAsync(win,SW_RESTORE);
    HWND popup=GetLastActivePopup(win);
    if(!popup||!IsWindowVisible(popup))popup=win;
    if(!SetForegroundWindow(popup)){
        FLASHWINFO flash{sizeof(flash),win,FLASHW_TRAY,2,0};
        FlashWindowEx(&flash);
    }
}

inline Reply deliver(HWND target,const Request& request){
    if(!request.valid())return Reply::Invalid;
    if(request.action==Action::Focus)return Reply::Accepted;
    const auto& text=request.file.native();
    COPYDATASTRUCT data{ULONG_PTR(request.action),DWORD((text.size()+1)*sizeof(wchar_t)),
                        const_cast<wchar_t*>(text.c_str())};
    DWORD_PTR response=0;
    if(!SendMessageTimeoutW(target,WM_COPYDATA,0,reinterpret_cast<LPARAM>(&data),
                            SMTO_ABORTIFHUNG|SMTO_BLOCK|SMTO_ERRORONEXIT,3000,&response))return Reply::Unresponsive;
    return Reply(response);
}

inline const char* explanation(Reply result){
    switch(result){
    case Reply::Accepted:return "";
    case Reply::Busy:return "Finish the current task in " SF_NAME " before opening another file or calibration.";
    case Reply::Unsaved:return "Keep or save the open work first. Use Open file in " SF_NAME " to replace it.";
    case Reply::OtherBuild:return "A different build of " SF_NAME " is open. Save your work, close it and reopen the app.";
    case Reply::Unresponsive:return SF_NAME " is still busy. The other window was left open.";
    default:return "Could not open the requested file in " SF_NAME ".";
    }
}

inline string acknowledgement(Reply status,DWORD pid,bool reused){
    ostringstream out;
    out<<"{\"ok\":"<<(status==Reply::Accepted?"true":"false")<<","<<identity
       <<",\"pid\":"<<pid<<",\"reused\":"<<(reused?"true":"false")<<",\"camera_started\":false";
    if(status!=Reply::Accepted)out<<",\"error\":"<<quoted(explanation(status));
    out<<"}";
    return out.str();
}
}
