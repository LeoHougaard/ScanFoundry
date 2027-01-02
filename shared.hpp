// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "guide.hpp"
// One producer per camera lock. A viewer never opens a USB handle. The
// producer skips a video update if the viewer is busy. No disk video spool.
struct Shared {
    struct Page {
        DWORD pid;
        ULONGLONG beat;
        int running,record,stop,table,preset,command,hasImage,seconds;
        char sid[96],status[320],capture[128];
        unsigned char bgra[640*512*4];
        guide::Stats stats;
        unsigned int count;
        guide::Dot dots[guide::View::capacity];
    };
    HANDLE file=nullptr,gate=nullptr;
    Page* page=nullptr;
    string session;
    bool test=false;
    ~Shared(){close();}
    void close(){
        if(page)UnmapViewOfFile(page);
        if(file)CloseHandle(file);
        if(gate)CloseHandle(gate);
        page=nullptr;file=gate=nullptr;
        session.clear();
    }
    bool open(bool writer){
        if(page)return true;
        auto name=test?L"Local\\InspireFusion.Test.v7":L"Local\\InspireFusion.Preview.v7";
        file=writer?CreateFileMappingW(INVALID_HANDLE_VALUE,nullptr,PAGE_READWRITE,0,sizeof(Page),name)
                   :OpenFileMappingW(FILE_MAP_ALL_ACCESS,FALSE,name);
        if(!file)return false;
        page=(Page*)MapViewOfFile(file,FILE_MAP_ALL_ACCESS,0,0,sizeof(Page));
        gate=CreateMutexW(nullptr,FALSE,test?L"Local\\InspireFusion.Test.Lock.v7":L"Local\\InspireFusion.Preview.Lock.v7");
        if(!page||!gate){close();return false;}
        return true;
    }
    struct Lock{
        HANDLE h;
        Lock(HANDLE m,int ms):h(m){
            DWORD r=WaitForSingleObject(m,ms);
            if(r!=WAIT_OBJECT_0 && r!=WAIT_ABANDONED)h=nullptr;
        }
        ~Lock(){if(h)ReleaseMutex(h);}
    };
    void begin(const string& id,bool table,int preset,int seconds){
        if(!open(true))return;
        Lock g(gate,100);if(!g.h)return;
        session=id;
        memset(page,0,sizeof(Page));page->pid=GetCurrentProcessId();
        page->running=1;page->table=table;page->preset=preset;page->seconds=seconds;
        page->beat=GetTickCount64();strcpy_s(page->sid,id.c_str());
        strcpy_s(page->status,"Connecting scanner...");
    }
    template<class S>void sync(S& live,bool image=false,bool end=false){
        if(!page)return;
        Lock g(gate,end?250:0);if(!g.h||session.empty()||session!=page->sid)return;
        if(page->command==3)live.stop=true;
        if(page->command==2)live.record=false;
        if(page->command==1&&!live.stop)live.record=true;
        page->command=0;
        page->beat=GetTickCount64();
        page->record=live.record;page->stop=live.stop;
        page->preset=live.calibrate?4:live.data.metal?3:live.data.preset;
        page->running=!end;
        lock_guard<mutex> lock(live.imageLock);
        strncpy_s(page->status,live.status.c_str(),_TRUNCATE);
        if(image&&live.preview.type()==CV_8UC4&&live.preview.size()==cv::Size(640,512)&&live.preview.isContinuous()){
            memcpy(page->bgra,live.preview.data,sizeof(page->bgra));page->hasImage=1;
            page->count=0;page->stats={};
            if(auto& frame=live.monitor){
                page->stats=frame->stats;
                page->count=(unsigned int)min(frame->dots.size(),guide::View::capacity);
                if(page->count)memcpy(page->dots,frame->dots.data(),page->count*sizeof(guide::Dot));
            }
        }
        if(end&&!live.data.base.empty()&&live.failure.empty())
            strncpy_s(page->capture,live.data.base.filename().string().c_str(),_TRUNCATE);
    }
    // 0 idle, 1 watching, 2 finished, 3 disconnected
    template<class S>int read(S& live,string& result,int cmd=0){
        if(!open(false))return 0;
        Lock g(gate,5);
        if(!g.h)return session.empty()?0:1;
        page->sid[95]=page->status[319]=page->capture[127]=0;
        if(GetTickCount64()-page->beat>20000 || page->sid[0]==0)
            return session.empty()?0:3;
        if(session.empty()){
            if(!page->running||(!test&&page->pid==GetCurrentProcessId()))return 0;
            session=page->sid;
        }
        if(session!=page->sid)return 3;
        if(cmd && page->running && !page->stop && page->command!=3)page->command=cmd;
        live.status=page->status;live.record=page->record;live.stop=page->stop;
        live.turntable=page->table;live.data.preset=page->preset;live.seconds=page->seconds;
        live.data.metal=page->preset==3;
        live.calibrate=page->preset==4;
        if(page->hasImage){
            cv::Mat(512,640,CV_8UC4,page->bgra).copyTo(live.preview);
            if(page->count>guide::View::capacity)return 3;
            auto frame=make_shared<guide::View>();frame->stats=page->stats;
            frame->dots.assign(page->dots,page->dots+page->count);
            live.temporary=frame->stats.temporary!=0;
            live.data.autoSurface=frame->stats.autoSurface!=0;
            live.monitor=move(frame);
        }
        if(page->running)return 1;
        result=page->capture;
        return 2;
    }
};
