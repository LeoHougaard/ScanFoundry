// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "mesh.hpp"
#include "relief_light.hpp"

// Only choices that can be applied to already measured frames belong here.
// The camera's exposure, recovery mode and tracking live on the Scan page.
struct MeshRecipe {
    int object,crop,pitch,estimator;
    float support;
    double confidence;
    bool detail;
    double featureMM=0;
    bool precisionMode=false;
    bool blend=true,refineFrames=false,onePiece=false,recordedDepth=false;
    string repeat="off";
    MeshEvidence::Mode evidence=MeshEvidence::Adaptive;

    MeshRecipe():MeshRecipe(0){}
    explicit MeshRecipe(int id):object(id){
        const auto& o=objects[id];
        crop=o.crop;pitch=o.grid;estimator=o.estimator;
        support=o.support;confidence=o.confidence;detail=o.detail;
    }
    auto key()const{
        return tie(object,crop,pitch,estimator,support,confidence,detail,featureMM,precisionMode,
                   blend,refineFrames,onePiece,recordedDepth,repeat,evidence);
    }
    bool operator==(const MeshRecipe& other)const{return key()==other.key();}
    bool modified()const{return !(*this==MeshRecipe(object));}
    bool canFitWidth()const{return blend&&detail&&!recordedDepth&&evidence!=MeshEvidence::All;}
    bool validWidth()const{return !featureMM||(canFitWidth()&&featureGrid(pitch,featureMM)==pitch);}
    string title()const{return string(objects[object].title)+(modified()?" *":"");}
    string surface()const{return precisionMode?"Precision":!blend?"Raw rays":refineFrames?"Fine + align":detail?"Fine detail":"Fast";}
    string evidenceName()const{
        return recordedDepth?"Recorded depth":evidence==MeshEvidence::Blue?"Blue only":
               evidence==MeshEvidence::All?"All returns":"Adaptive";
    }
    Mesh preview(const Capture& capture)const{
        Mesh m;
        m.repeat=repeat;m.depth.enabled=!recordedDepth;
        m.detail.enabled=detail;m.detail.precisionMode=precisionMode;m.detail.featureMM=featureMM;
        m.frameFit.enabled=refineFrames;m.mainOnly=onePiece;
        m.pitch=gridSpacing[pitch];
        if(blend){m.method=estimator;m.confidence=confidence;}
        m.small=crop==2;m.part=crop==3;m.surfels=blend;
        m.evidence.mode=evidence;m.autoPlate=crop==4;
        m.build(capture,crop!=0,support,false);
        return m;
    }
};

struct MeshAlternative {
    Mesh mesh;
    MeshRecipe recipe;
    Points picks;
    ReliefLight lighting;
    bool available()const{return !mesh.faces.empty();}
};

// Offer the matching local recording only for the three native export
// names. A mesh can include extra passes, so this is always the base scan.
inline fs::path baseRecording(const fs::path& ply){
    if(ply.extension()!=L".ply")return {};
    auto name=ply.stem().wstring();
    auto matches=[&](const wstring& pattern){
        if(name.size()!=pattern.size())return false;
        for(size_t i=0;i<name.size();i++)
            if(pattern[i]=='#'?(name[i]<'0'||name[i]>'9'):name[i]!=pattern[i])return false;
        return true;
    };
    wstring stem=L"Laser_########_######_######";
    if(!matches(stem)&&!matches(stem+L"_mesh_######_######")&&!matches(stem+L"_points_######_######"))return {};
    auto p=ply.parent_path()/(name.substr(0,stem.size())+L".npz");
    error_code ec;
    return fs::is_regular_file(p,ec)?p:fs::path{};
}

// Settings travel with single-pass desktop exports. Keep the standard PLY
// header intact for older viewers. No paths, executable options or camera
// controls are read from this file.
struct MeshRecord {
    static fs::path path(fs::path mesh){return mesh.replace_extension(L".settings.json");}
    static string encode(const MeshRecipe& r,const Capture& scan){
        ostringstream s;
        s<<"{\n  \"format\": \"inspire-review-1\", \"samples\": "<<scan.samples
         <<", \"frames\": "<<scan.frames.size()<<", \"marker_model\": "<<scan.markerModel
         <<",\n  \"object\": "<<quoted(objects[r.object].id)
         <<", \"grid_mm\": "<<gridSpacing[r.pitch]<<", \"support\": "<<r.support
         <<", \"feature_mm\": "<<r.featureMM
         <<", \"crop\": "<<quoted(crops[r.crop])
         <<",\n  \"surface\": "<<quoted(r.precisionMode?"precision":!r.blend?"rays":r.refineFrames?"align":r.detail?"detail":"fast")
         <<", \"estimator\": "<<quoted(estimatorNames[r.estimator])<<", \"confidence\": "<<r.confidence
         <<",\n  \"evidence\": "<<quoted(r.evidence==MeshEvidence::Adaptive?"adaptive":r.evidence==MeshEvidence::Blue?"blue":"all")
         <<", \"recorded_depth\": "<<r.recordedDepth<<", \"repeat\": "<<quoted(r.repeat)
         <<", \"largest_only\": "<<r.onePiece<<"\n}\n";
        return s.str();
    }
    inline static constexpr const char* crops[]={"full","plate","small","part","auto"};
    static optional<MeshRecipe> decode(const string& json,const Capture& scan){
        if(json.empty()||json.size()>2048||json.front()!='{')return {};
        try{
            cv::FileStorage f(json,cv::FileStorage::READ|cv::FileStorage::MEMORY|cv::FileStorage::FORMAT_JSON);
            if(!f.isOpened()||string(f["format"])!="inspire-review-1"||
               int(f["samples"])!=scan.samples||int(f["frames"])!=int(scan.frames.size())||
               !f["marker_model"].isInt()||int(f["marker_model"])!=scan.markerModel)return {};
            MeshRecipe r(objectIndex(string(f["object"])));
            auto lookup=[](auto& choices,const auto& v){
                for(int i=0;i<int(size(choices));i++)if(v==choices[i])return i;
                throw runtime_error("Unknown mesh setting");
            };
            r.pitch=lookup(gridSpacing,double(f["grid_mm"]));
            if(!f["feature_mm"].empty()){
                auto field=f["feature_mm"];
                if(!field.isInt()&&!field.isReal())return {};
                r.featureMM=featureWidths[featureIndex(double(field))];
            }
            r.crop=lookup(crops,string(f["crop"]));
            r.estimator=lookup(estimatorNames,string(f["estimator"]));
            r.confidence=double(f["confidence"]);
            r.support=float(f["support"]);
            if(f["confidence"].empty()||!(r.confidence>=0&&r.confidence<=1)||
               !(r.support==1||r.support==1.5f||r.support==2||r.support==3||r.support==4))return {};
            string surface=f["surface"];
            if(surface!="rays"&&surface!="fast"&&surface!="detail"&&surface!="align"&&surface!="precision")return {};
            r.blend=surface!="rays";r.refineFrames=surface=="align";r.precisionMode=surface=="precision";r.detail=surface=="detail"||r.refineFrames||r.precisionMode;
            r.repeat=string(f["repeat"]);
            if(r.repeat!="views"&&r.repeat!="off")return {};
            r.evidence=MeshEvidence::parse(string(f["evidence"]));
            for(auto field:{"largest_only","recorded_depth"})
                if(!f[field].isInt()||(int(f[field])!=0&&int(f[field])!=1))return {};
            r.onePiece=int(f["largest_only"])==1;r.recordedDepth=int(f["recorded_depth"])==1;
            if(r.precisionMode&&!r.canFitWidth())return {};
            if((r.recordedDepth&&r.evidence!=MeshEvidence::Adaptive)||!r.validWidth())return {};
            return r;
        }catch(const exception&){return {};}
    }
    static optional<MeshRecipe> read(const fs::path& mesh,const Capture& scan){
        auto name=path(mesh);error_code ec;
        if(fs::file_size(name,ec)>2048||ec)return {};
        ifstream in(name,ios::binary);
        string data(2049,'\0');in.read(data.data(),data.size());data.resize(size_t(in.gcount()));
        return decode(data,scan);
    }
    static bool write(const fs::path& mesh,const MeshRecipe& r,const Capture& scan){
        auto dest=path(mesh),tmp=dest;tmp+=L".partial";
        string text=encode(r,scan);
        HANDLE file=CreateFileW(tmp.c_str(),GENERIC_WRITE,0,nullptr,CREATE_NEW,FILE_ATTRIBUTE_NORMAL,nullptr);
        if(file==INVALID_HANDLE_VALUE)return false;
        DWORD n=0;bool ok=WriteFile(file,text.data(),DWORD(text.size()),&n,nullptr)&&n==text.size();
        if(!CloseHandle(file)||!ok||!MoveFileW(tmp.c_str(),dest.c_str())){
            DeleteFileW(tmp.c_str());return false;
        }
        return true;
    }
};
