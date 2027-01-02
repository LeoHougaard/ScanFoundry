// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"

// Read only uncompressed, little-endian Scan captures.
inline Capture readArchive(istream& in,fs::path file){
    if(!in)throw runtime_error("Cannot read capture");
    in.exceptions(ios::badbit|ios::failbit);
    auto num=[&](){uint32_t x;in.read((char*)&x,4);return x;};
    auto word=[&](){uint16_t x;in.read((char*)&x,2);return x;};
    Cloud points;vector<float> poses;vector<int> lengths;vector<double> errors,times;Capture cap;
    for(int entry=0;entry<10;entry++){
        if(num()!=0x04034b50)break;
        word();word();
        if(word()!=0)throw runtime_error("Unsupported compressed capture");
        num();auto checksum=num();auto n=num();num();auto len=word(),extra=word();
        string name(len,' ');in.read(name.data(),len);
        if(n==0xffffffff && extra>=20){
            num();n=num();in.seekg(extra-8,ios::cur);
        }else in.seekg(extra,ios::cur);
        if(n>(name=="xyz.npy"?sizeof(P)*scanSamples+65536:150000000)||n<10)throw runtime_error("Capture size out of bounds");
        vector<unsigned char> bytes(n);
        in.read((char*)bytes.data(),n);
        if(crc32(0,bytes.data(),n)!=checksum)throw runtime_error("Capture checksum mismatch");
        size_t start=10+bytes[8]+256*bytes[9];
        if(start>=n || bytes[0]!=147 || bytes[6]!=1)throw runtime_error("Unrecognized array");
        auto copyData=[&](auto& dst){
            size_t stride=sizeof(dst[0]);if((n-start)%stride)throw runtime_error("Invalid array length");
            dst.resize((n-start)/stride);memcpy(dst.data(),bytes.data()+start,n-start);
        };
        if(name=="xyz.npy")copyData(points);
        else if(name=="lengths.npy")copyData(lengths);
        else if(name=="poses.npy")copyData(poses);
        else if(name=="markers.npy")copyData(cap.world);
        else if(name=="errors.npy")copyData(errors);
        else if(name=="observations.npy"){
            cap.hasMarkerJournal=(n-start)%32==0&&(n-start)>=32*350;
            if((n-start)%32==0&&(n-start)<=32*1000000)copyData(cap.observations);
        }
        else if(name=="frame_times.npy")copyData(times);
        else if(name=="rectified_camera.npy"){
            vector<double> spec;copyData(spec);
            if(spec.size()!=14||!(spec[0]>=1&&spec[0]<=4294967295.&&spec[0]==floor(spec[0]))||
               !(spec[1]==0||spec[1]==1))throw runtime_error("Invalid stereo calibration record");
            cap.calibrationKey=unsigned(spec[0]);cap.table=spec[1]==1;cap.camera.scale=spec[2];
            copy(spec.begin()+3,spec.end(),cap.camera.bias.begin());
            if(!cap.camera.valid())throw runtime_error("Invalid recorded stereo correction");
        }
        else if(name=="marker_model.npy"){
            vector<int> id;copyData(id);
            if(id.size()!=1||id[0]<1||id[0]>2)throw runtime_error("Invalid marker model");
            cap.markerModel=id[0];
        }
        else if(name=="object.npy"){
            vector<int> id;copyData(id);
            if(id.size()!=1||id.front()<0||id.front()>=int(size(objects)))throw runtime_error("Invalid object setting");
            cap.object=id.front();
        }
    }
    if(points.empty() || lengths.empty() || lengths.size()>scanFrames || poses.size()!=lengths.size()*12 || cap.world.size()<4)
        throw runtime_error("Not a Scan laser capture");
    for(auto p:points)if(!(p.dot(p)<1e7f && p[2]>0))throw runtime_error("Invalid point coordinates");
    for(auto p:cap.world)if(!(p.dot(p)<1e7))throw runtime_error("Invalid marker coordinates");
    for(float f:poses)if(!(abs(f)<4000))throw runtime_error("Invalid pose");
    if(!times.empty()){
        if(times.size()!=lengths.size())throw runtime_error("Incorrect number of frame timestamps");
        double prev=-1;
        for(double t:times){
            if(!(t>=0&&t>prev&&isfinite(t)))throw runtime_error("Invalid frame timestamp");
            prev=t;
        }
    }
    cap.base=file;cap.base.replace_extension();
    size_t offset=0,j=0;
    for(int n:lengths){
        if(n<0 || offset+size_t(n)>points.size())throw runtime_error("Inconsistent frame length");
        Frame frame;
        for(int i=0;i<3;i++){
            for(int k=0;k<3;k++)frame.pose.R(i,k)=poses[j++];
            frame.pose.t[i]=poses[j++];
        }
        if(cv::norm(frame.pose.R*frame.pose.R.t()-M::eye())>.01)
            throw runtime_error("Invalid rotation");
        frame.xyz.assign(points.begin()+offset,points.begin()+offset+n);offset+=n;
        frame.hasFit=errors.size()==lengths.size();
        if(!times.empty())frame.seconds=times[cap.frames.size()];
        frame.error=frame.hasFit?errors[cap.frames.size()]:0;
        if(!(frame.error>=0&&frame.error<1e4))throw runtime_error("Invalid marker error");
        cap.frames.push_back(move(frame));
    }
    if(offset!=points.size())throw runtime_error("Capture length mismatch");
    cap.samples=int(points.size());return cap;
}
inline Capture loadScan(fs::path file){
    ifstream in(file,ios::binary);
    return readArchive(in,file);
}
