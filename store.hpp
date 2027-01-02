// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"
#include "objects.hpp"
#include "profile.hpp"
#include <zlib.h>
#include <io.h>
#include <sys/locking.h>
#include <fcntl.h>

struct Frame {
    Pose pose;
    Cloud xyz;
    double error;
    bool flipped=false;
    int pass=0;
    bool hasFit=true;
    double seconds=-1;
    double alignmentRms=0;
    // A moved pass is registered to the object. Its plate is no longer
    // a measurement of the support under the reference part.
    bool repositioned=false;
    bool suppliesSupport()const{return !flipped&&!repositioned;}
    double fitVariance()const{return error*error+alignmentRms*alignmentRms;}
};
struct Capture {
    int object=-1;
    bool table=false;
    bool movingRefined=false;
    int isolated=0;
    int stabilized=0;
    bool metal=false;
    bool autoSurface=false;
    int sensitive=0;
    string profile="factory";
    // The original disparity scale and per-emitter offsets belong to
    // this acquisition, regardless of later changes to the active profile.
    Correction camera;
    unsigned calibrationKey=0;
    bool mixedOptics=false;
    double radiansPerSec=0,gap=0;
    vector<Frame> frames;
    Points world;
    // Each appended pass can have a different plate placement. Local to
    // this reconstruction, indexed by Frame::pass - 1 in base coordinates.
    vector<Points> passTargets;
    // Keep each added pass's own time domain. Empty entries identify
    // fixed turns, older marker models or landmark-only attachments.
    vector<vector<cv::Vec4d>> passJournals;
    vector<cv::Vec4d> observations;
    int received=0,processed=0,rejected=0,samples=0;
    int priorityFrames=0;
    bool faintReturns=false;
    int recovered=0;
    int markerModel=0,correctedMarkers=0;
    bool hasMarkerJournal=false;
    double pivotShift=0;
    string markerGeometry()const{
        ostringstream s;
        s<<",\"marker_model\":"<<quoted(markerModel==1?"perspective_checked":markerModel==2?"legacy_6mm_pivot":"as_recorded")
         <<",\"legacy_pivot_shift_mm\":"<<pivotShift;
        return s.str();
    }
    double duration=0,jpeg=0,rect=0,markers=0,lines=0;
    int preset=1, nearMM=200,farMM=400;
    fs::path base;
    uint64_t savedBytes=0;
    string savedLabel()const{
        ostringstream s;s<<"Saved "<<fixed<<setprecision(1)<<savedBytes/1e6<<" MB";
        return s.str();
    }
    string metrics() const{
        ostringstream s;
        s<<fixed<<setprecision(4)<<"\"engine\":\"C++\",\"preset\":\""<<(preset==1?"parallel":"alternate")
         <<"\",\"near_mm\":"<<nearMM<<",\"far_mm\":"<<farMM<<",\"received\":"<<received
         <<",\"processed\":"<<processed<<",\"accepted\":"<<frames.size()<<",\"rejected\":"<<rejected
         <<",\"metal\":"<<(metal?"true":"false")
         <<",\"auto_surface\":"<<(autoSurface?"true":"false")
         <<",\"sensitive_before_sampling\":"<<sensitive
         <<",\"part_priority_frames\":"<<priorityFrames
         <<",\"faint_recovery\":"<<(faintReturns?"true":"false")
         <<",\"extra_before_sampling\":"<<recovered
         <<markerGeometry()<<",\"perspective_corrected_markers\":"<<correctedMarkers
         <<",\"object\":\""<<(object<0?"custom":objects[object].id)<<"\""
         <<",\"profile\":"<<quoted(profile)
         <<",\"cloud_kind\":\"registered_returns\""
         <<",\"samples\":"<<samples<<",\"stream_seconds\":"<<duration
         <<",\"table_refined\":"<<(table?"true":"false")<<",\"radians_per_second\":"<<radiansPerSec
         <<",\"moving_refined\":"<<(movingRefined?"true":"false")
         <<",\"isolated_frames\":"<<isolated
         <<",\"stabilized_frames\":"<<stabilized
         <<",\"largest_turntable_gap_deg\":"<<(table?to_string(gap):"null")
         <<",\"markers_in_map\":"<<world.size()<<",\"stage_ms\":{\"decode\":"<<jpeg
         <<",\"rectify\":"<<rect<<",\"markers\":"<<markers<<",\"stripes\":"<<lines<<"}";
        return s.str();
    }
};

// Write standard little-endian NPY entries in a stored ZIP. This keeps native
// captures readable by other tools, with no runtime interpreter dependency.
class Archive {
    struct Entry {string name;uint32_t crc,size,start;};
    vector<Entry> entries;
    ofstream f;
    void word(uint16_t n){f.write((char*)&n,2);}
    void num(uint32_t n){f.write((char*)&n,4);}
public:
    Archive(fs::path p):f(p,ios::binary){f.exceptions(ios::badbit|ios::failbit);}
    void add(string name,string format,string shape,const void* ptr,size_t bytes){
        name+=".npy";
        string h="{'descr': '"+format+"', 'fortran_order': False, 'shape': ("+shape+"), }";
        h+=string((64-(11+h.size())%64)%64,' ')+"\n";
        string b="\x93NUMPY\x01\x00"s;
        uint16_t len=uint16_t(h.size());
        b.append((char*)&len,2);b+=h;
        uint32_t crc=crc32(0,(const Bytef*)b.data(),(uInt)b.size());
        crc=crc32(crc,(const Bytef*)ptr,(uInt)bytes);
        uint32_t size=uint32_t(b.size()+bytes);
        entries.push_back({name,crc,size,uint32_t(f.tellp())});
        num(0x04034b50);word(20);word(0);word(0);word(0);word(33);
        num(crc);num(size);num(size);word(uint16_t(name.size()));word(0);
        f<<name<<b;f.write((const char*)ptr,bytes);
    }
    void close(){
        auto start=uint32_t(f.tellp());
        for(auto &e:entries){
            num(0x02014b50);word(20);word(20);word(0);word(0);word(0);word(33);
            num(e.crc);num(e.size);num(e.size);word(uint16_t(e.name.size()));
            word(0);word(0);word(0);word(0);num(0);num(e.start);f<<e.name;
        }
        auto end=uint32_t(f.tellp());
        num(0x06054b50);word(0);word(0);word(uint16_t(entries.size()));word(uint16_t(entries.size()));
        num(end-start);num(start);word(0);f.close();
    }
};

string stamp(){
    SYSTEMTIME t;GetLocalTime(&t);
    char b[80];
    sprintf_s(b,"Laser_%04u%02u%02u_%02u%02u%02u_%03u%03u",t.wYear,t.wMonth,t.wDay,t.wHour,t.wMinute,t.wSecond,t.wMilliseconds,GetCurrentProcessId()%1000);
    return b;
}
constexpr uint64_t freeReserve=100000000000ULL;
// A scan stops on a physical data budget. Allow a full final frame.
constexpr int scanSamples=24000000,scanFrames=30000;
constexpr uint64_t captureBudget=32ULL*scanSamples+32000000;
inline int scanCapacity(int samples,size_t frames){
    return min((scanSamples-samples)/1550,scanFrames-int(frames));
}
// The reserve protects unattended jobs. A person saving from Studio needs
// enough space for the output itself. Keep command-line callers guarded by default.
enum class StorageUse { Agent, Desktop };
constexpr uint64_t spaceShortfall(uint64_t available,uint64_t need,StorageUse use=StorageUse::Agent){
    const uint64_t reserve=use==StorageUse::Agent?freeReserve:0;
    return available<reserve+need?reserve+need-available:0;
}
static_assert(spaceShortfall(captureBudget,captureBudget,StorageUse::Desktop)==0);
static_assert(spaceShortfall(captureBudget-1,captureBudget,StorageUse::Desktop)==1);
static_assert(spaceShortfall(freeReserve+captureBudget-1,captureBudget)==1);
static_assert(spaceShortfall(freeReserve+captureBudget,captureBudget)==0);
inline uint64_t availableSpace(fs::path dir){
    while(!dir.empty()&&!fs::exists(dir)&&dir!=dir.parent_path())dir=dir.parent_path();
    return fs::space(dir).available;
}
void ensureSpace(fs::path dir,uint64_t need,StorageUse use=StorageUse::Agent){
    auto deficit=spaceShortfall(availableSpace(dir),need,use);
    if(deficit)throw runtime_error("Free "+to_string((deficit+999999)/1000000)+
        (use==StorageUse::Agent?" MB to keep 100 GB available.":" MB to save these files."));
    fs::create_directories(dir);
}
uint64_t captureBytes(const Capture& run){
    // XYZ in NPZ and PLY, poses, counts, fit errors, marker data and headers.
    return 2ULL*sizeof(P)*run.samples+68ULL*run.frames.size()+sizeof(V)*run.world.size()
           +sizeof(cv::Vec4d)*run.observations.size()+65536;
}
// Publish the archive last, so a failed write is never listed as a scan.
// Keep the in-memory frames available to retry and remove our partial files.
struct PendingScan {
    fs::path base,files[3],temp[3];
    int published=0;
    explicit PendingScan(const fs::path& folder):base(folder/stamp()){
        const wchar_t* suffix[]={L".ply",L".json",L".npz"};
        for(int i=0;i<3;i++){
            files[i]=base;files[i]+=suffix[i];
            temp[i]=files[i];temp[i]+=L".partial";
            if(fs::exists(files[i])||fs::exists(temp[i]))throw runtime_error("Scan name in use. Try saving again.");
        }
    }
    void finish(Capture& run){
        uint64_t bytes=0;
        for(const auto& p:temp)bytes+=fs::file_size(p);
        for(;published<3;published++)
            if(!MoveFileW(temp[published].c_str(),files[published].c_str()))
                throw runtime_error("Could not finish saving the scan. Check the export folder.");
        run.base=base;run.savedBytes=bytes;
    }
    ~PendingScan(){
        if(published==3)return;
        for(int i=0;i<3;i++)DeleteFileW((i<published?files[i]:temp[i]).c_str());
    }
};
void saveCapture(Capture &run,fs::path dir,StorageUse use=StorageUse::Agent){
    if(!run.samples)return;
    ensureSpace(dir,captureBytes(run),use);
    PendingScan output(dir);
    Cloud points;points.reserve(run.samples);
    vector<float> poses;
    vector<int32_t> lengths;
    vector<double> errors,times;
    ofstream ply(output.temp[0],ios::binary);
    ply.exceptions(ios::badbit|ios::failbit);
    ply<<"ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 mm\nelement vertex "<<run.samples<<"\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    for(auto &f:run.frames){
        errors.push_back(f.error);times.push_back(f.seconds);lengths.push_back(int(f.xyz.size()));
        for(int i=0;i<3;i++){
            for(int j=0;j<3;j++)poses.push_back(float(f.pose.R(i,j)));
            poses.push_back(float(f.pose.t[i]));
        }
        points.insert(points.end(),f.xyz.begin(),f.xyz.end());
        Cloud aligned;aligned.reserve(f.xyz.size());
        for(P p:f.xyz)aligned.emplace_back(f.pose(V(p)));
        ply.write((char*)aligned.data(),aligned.size()*sizeof(P));
    }
    ply.close();
    Archive zip(output.temp[2]);
    string n=to_string(lengths.size());
    zip.add("xyz","<f4",to_string(points.size())+", 3",points.data(),sizeof(P)*points.size());
    zip.add("poses","<f4",n+", 3, 4",poses.data(),4*poses.size());
    zip.add("lengths","<i4",n+",",lengths.data(),4*lengths.size());
    zip.add("markers","<f8",to_string(run.world.size())+", 3",run.world.data(),sizeof(V)*run.world.size());
    zip.add("errors","<f8",n+",",errors.data(),8*errors.size());
    if(run.markerModel)zip.add("marker_model","<i4","1,",&run.markerModel,4);
    if(run.object>=0)zip.add("object","<i4","1,",&run.object,4);
    if(!run.observations.empty())zip.add("observations","<f8",to_string(run.observations.size())+", 4",run.observations.data(),32*run.observations.size());
    // The journal includes rejected views. Preserve the exact successful
    // frame times so offline refitting never shifts IDs after tracking loss.
    if(!run.table&&!run.observations.empty()&&!times.empty()&&times.front()>=0&&
       adjacent_find(times.begin(),times.end(),greater_equal<double>())==times.end())
        zip.add("frame_times","<f8",n+",",times.data(),8*times.size());
    if(run.calibrationKey&&!run.mixedOptics){
        // Append after the old fields for compatibility with older readers.
        array<double,14> camera{double(run.calibrationKey),double(run.table),run.camera.scale};
        copy(run.camera.bias.begin(),run.camera.bias.end(),camera.begin()+3);
        zip.add("rectified_camera","<f8","14,",camera.data(),sizeof(camera));
    }
    zip.close();
    sort(errors.begin(),errors.end());
    ofstream json(output.temp[1]);json.exceptions(ios::badbit|ios::failbit);
    json<<"{"<<run.metrics()<<",\"median_marker_fit_mm\":"<<errors[errors.size()/2]<<"}";json.close();
    output.finish(run);
}
