// SPDX-License-Identifier: AGPL-3.0-or-later
// INSPIRE 2 only. Fixed camera presets. No free-form device commands.
#pragma once
#include <cfgmgr32.h>
#include <hidsdi.h>
#include <vector>
#include <cwchar>
#pragma comment(lib,"cfgmgr32.lib")
#pragma comment(lib,"hid.lib")
struct Controller {
    HANDLE handle = INVALID_HANDLE_VALUE;
    bool active = false;
    Controller() {
        GUID guid;
        HidD_GetHidGuid(&guid);
        ULONG size = 0;
        if (CM_Get_Device_Interface_List_SizeW(&size,&guid,nullptr,CM_GET_DEVICE_INTERFACE_LIST_PRESENT)!=CR_SUCCESS)
            throw std::runtime_error("HID enumeration failed.");
        std::vector<wchar_t> names(size);
        if (CM_Get_Device_Interface_ListW(&guid,nullptr,names.data(),size,CM_GET_DEVICE_INTERFACE_LIST_PRESENT)!=CR_SUCCESS)
            throw std::runtime_error("HID enumeration changed.");
        std::wstring path;
        for (auto s=names.data();*s;s+=wcslen(s)+1) {
            if (!StrStrIW(s,L"vid_2207&pid_110c&mi_04")) continue;
            if (!path.empty()) throw std::runtime_error("Connect just one scanner.");
            path=s;
        }
        if (path.empty()) throw std::runtime_error("Scanner control interface unavailable.");
        handle=CreateFileW(path.c_str(),GENERIC_READ|GENERIC_WRITE,FILE_SHARE_READ|FILE_SHARE_WRITE,
                           nullptr,OPEN_EXISTING,FILE_FLAG_OVERLAPPED,nullptr);
        if (handle==INVALID_HANDLE_VALUE) throw std::runtime_error("Scanner controls are busy or inaccessible.");
        wchar_t product[128]={};
        HidD_GetProductString(handle,product,sizeof(product));
        PHIDP_PREPARSED_DATA data=nullptr;
        HIDP_CAPS caps={};
        if (HidD_GetPreparsedData(handle,&data)) {
            HidP_GetCaps(data,&caps);
            HidD_FreePreparsedData(data);
        }
        fprintf(stderr,"HID %ls  in %d  out %d\n",product,caps.InputReportByteLength,caps.OutputReportByteLength);
        if (caps.OutputReportByteLength!=1025) {
            CloseHandle(handle);
            throw std::runtime_error("Unexpected control report size.");
        }
    }
    Controller(const Controller&)=delete;
    ~Controller() {
        if (active) try { pause(); } catch (...) { fprintf(stderr,"Unable to confirm scanner pause. Disconnect USB.\n"); }
        CloseHandle(handle);
    }
private:
    // Framing from vybesforge/revopointinspire2-forge. Windows prepends report ID zero.
    void setting(const char *fixed) {
        unsigned char report[1025]={0,'Z','Z','Z','Z',1,1,0,16};
        int length=sprintf_s(reinterpret_cast<char*>(report+45),980,"echo s %s >/dev/rk_preisp",fixed);
        ++length;  // The observed Windows payload length includes the terminating zero.
        memcpy(report+41,&length,4);
        OVERLAPPED ov={};
        ov.hEvent=CreateEventW(nullptr,TRUE,FALSE,nullptr);
        if (!ov.hEvent) throw std::runtime_error("Unable to start scanner control.");
        DWORD written=0;
        BOOL ok=WriteFile(handle,report,sizeof(report),&written,&ov);
        if (!ok && GetLastError()==ERROR_IO_PENDING) {
            if (WaitForSingleObject(ov.hEvent,1000)!=WAIT_OBJECT_0) CancelIoEx(handle,&ov);
            ok=GetOverlappedResult(handle,&ov,&written,TRUE);
        }
        CloseHandle(ov.hEvent);
        if (!ok || written!=sizeof(report)) throw std::runtime_error("Scanner control write failed.");
    }
public:
    void laser(bool alternate) {
        active=true;
        setting("0x707 200 400"); Sleep(240);
        setting("0x3001 11"); Sleep(520);
        setting("0x488 0"); Sleep(15);
        setting("0xb07 6"); Sleep(80);
        setting("0xb03 0"); Sleep(180);
        setting("0xb01 1"); Sleep(315);
        setting("0xb04 1"); Sleep(315);
        setting("0xb06 1500"); Sleep(65);
        setting("0x910 7000"); Sleep(15);
        setting("0x911 1000"); Sleep(15);
        setting("0x48d 255"); Sleep(15);
        setting("0xb08 935"); Sleep(15);
        setting("0xb07 6"); Sleep(270);
        setting("0xb04 1"); Sleep(770);
        setting("0x701 1"); Sleep(400);
        if (alternate) {
            setting("0x488 1"); Sleep(15);
            setting("0xb07 3");
        }
    }
    void pause() {
        if (active) setting("0xb04 0");
        setting("0x483");
        active=false;
    }
    void fullField() {
        pause();
        Sleep(660);
        setting("0x707 200 400"); Sleep(100);
        setting("0x904 0"); Sleep(410);
        setting("0x702 640 512"); Sleep(410);
        active=true;
        setting("0x481 1"); Sleep(1350);
        setting("0x488 0"); Sleep(100);
        setting("0xb07 16"); Sleep(100);
        setting("0xb03 0"); Sleep(100);
        setting("0x483"); Sleep(660);
        setting("0xa05 1");
        setting("0x481 1"); Sleep(550);
        setting("0xb01 1"); Sleep(110);
        setting("0xb06 1500");
        setting("0x910 7000");
        setting("0x911 4000");
        setting("0xb07 16");
        setting("0xb05 0");
        setting("0x707 200 400");
        setting("0x705 10");
        setting("0xa04 0"); Sleep(250);
        setting("0xb04 1");
    }
};
