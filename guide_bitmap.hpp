// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "dashboard.hpp"

// Render the dashboard to private memory. This path never reads a display
// or opens a window. Both the CLI snapshot and replay tests use it.
struct GuideBitmap {
    int width,height;
    HDC dc{};
    HBITMAP bmp{};
    HGDIOBJ old{};
    HFONT body{},title{},small{};
    void* bytes=nullptr;
    Dashboard dash;
    GuideBitmap(int w,int h):width(w),height(h){
        if(w<900||w>4096||h<630||h>2304)throw runtime_error("Invalid dashboard dimensions");
        dc=CreateCompatibleDC(nullptr);
        if(!dc)throw runtime_error("No memory device context");
        BITMAPINFO bi{};
        auto &b=bi.bmiHeader;b.biSize=sizeof(b);b.biWidth=w;b.biHeight=-h;
        b.biPlanes=1;b.biBitCount=32;
        bmp=CreateDIBSection(dc,&bi,DIB_RGB_COLORS,&bytes,nullptr,0);
        if(!bmp){DeleteDC(dc);throw runtime_error("No memory for the scan preview");}
        old=SelectObject(dc,bmp);
        auto font=[](int n,int weight){return CreateFontW(-n,0,0,0,weight,0,0,0,DEFAULT_CHARSET,
            OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,DEFAULT_PITCH,L"Segoe UI");};
        body=font(15,FW_SEMIBOLD);title=font(24,FW_SEMIBOLD);small=font(13,FW_NORMAL);
        dash.layout(w,h,1.f,body,title,small);dash.reset();
    }
    GuideBitmap(const GuideBitmap&)=delete;
    ~GuideBitmap(){
        SelectObject(dc,old);DeleteObject(bmp);DeleteDC(dc);
        DeleteObject(body);DeleteObject(title);DeleteObject(small);
    }
    void paint(const Live& live,bool replay=false){
        if(!live.monitor||live.preview.empty())throw runtime_error("No preview data");
        dash.paint(dc,live.preview,*live.monitor,true,live.record,live.stop,true,replay);
        GdiFlush();
    }
    string bitmap()const{
        BITMAPINFOHEADER b{};b.biSize=sizeof(b);b.biWidth=width;b.biHeight=-height;b.biPlanes=1;b.biBitCount=32;
        BITMAPFILEHEADER f{};f.bfType=0x4d42;f.bfOffBits=sizeof(b)+sizeof(f);f.bfSize=f.bfOffBits+width*height*4;
        string result;result.reserve(f.bfSize);
        result.append((char*)&f,sizeof(f));result.append((char*)&b,sizeof(b));result.append((char*)bytes,width*height*4);
        return result;
    }
};
