// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"
#include <zlib.h>

// Only adjusts Inspire Fusion's reconstruction, never the scanner. Bias
// is expressed as rectified pixel disparity, independently for each line.
struct Correction {
    double scale=1;
    // Included in bias, in pixels. Keep it separate for later plate checks
    // because line-to-line residuals cannot identify a common depth shift.
    double common=0;
    array<double,11> bias{};
    string id="factory";
    bool valid() const{
        if(!(abs(scale-1)<=.005 && abs(common)<=.45))return false;
        for(double b:bias)if(!(abs(b)<=.7))return false;
        return true;
    }
    static unsigned key(const fs::path& dir){
        ifstream f(dir/"calibration.json",ios::binary);
        string s((istreambuf_iterator<char>(f)),{});
        if(s.empty())throw runtime_error("Missing calibration file");
        return crc32(0,(Bytef*)s.data(),unsigned(s.size()));
    }
    static fs::path path(const fs::path& state){return state/"plate-profile.json";}
    static Correction read(const fs::path& dir,const fs::path& state){
        Correction p;
        if(!fs::exists(path(state)))return p;
        cv::FileStorage f(path(state).string(),cv::FileStorage::READ);
        if(!f.isOpened()||string(f["source"])!=to_string(key(dir))||f["bias"].size()!=11)
            throw runtime_error("Profile mismatch. Select factory settings under Calibrate.");
        p.id=string(f["id"]);p.scale=double(f["scale"]);
        if(!f["common_px"].empty())p.common=double(f["common_px"]);
        for(int i=0;i<11;i++)p.bias[i]=double(f["bias"][i]);
        if(!p.valid()||p.id.empty()||p.id.find_first_not_of("_0123456789")!=string::npos)
            throw runtime_error("Invalid local plate profile. Restore factory settings.");
        return p;
    }
    void save(const fs::path& dir,const fs::path& state)const{
        if(!valid())throw runtime_error("Correction outside limits");
        fs::create_directories(state);
        auto tmp=state/("profile-"+to_string(GetCurrentProcessId())+".tmp");
        ofstream f(tmp);f.exceptions(ios::failbit|ios::badbit);
        f<<setprecision(12)<<"{\"id\":"<<quoted(id)<<",\"source\":"<<quoted(to_string(key(dir)))
         <<",\"scale\":"<<scale<<",\"common_px\":"<<common<<",\"bias\":[";
        for(int i=0;i<11;i++)f<<(i?",":"")<<bias[i];
        f<<"]}\n";f.close();
        if(!MoveFileExW(tmp.c_str(),path(state).c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))
            throw runtime_error("Cannot install local profile");
    }
};
