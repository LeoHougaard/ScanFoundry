// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Read the native and legacy Scan binary layouts.
inline Mesh readMesh(fs::path path){
    ifstream in(path,ios::binary);in.exceptions(ios::badbit|ios::failbit);
    auto line=[&](){char b[160];in.getline(b,sizeof(b));return string(b);};
    auto expect=[&](string s){if(line()!=s)throw runtime_error("Expected a Scan triangle PLY.");};
    auto size=[&](string s,string prefix){
        if(s.find(prefix)!=0)throw runtime_error("Invalid PLY element");
        int n=stoi(s.substr(prefix.size()));if(n<1||n>(prefix=="element vertex "?scanSamples:12000000))throw runtime_error("Mesh size out of range.");
        return n;
    };
    expect("ply");expect("format binary_little_endian 1.0");
    auto tag=line();
    bool vtk=tag=="comment VTK generated PLY File";
    if(vtk)expect("obj_info vtkPolyData points and polygons: vtk4.0");
    else if(tag!="comment INSPIRE 2 mm"&&tag!="comment INSPIRE 2 laser mm")throw runtime_error("Expected a Scan PLY.");
    int nv=size(line(),"element vertex ");
    for(string axis:{"x","y","z"})expect("property float "+axis);
    string next=line();
    bool normals=vtk&&next=="property float nx";
    if(normals){expect("property float ny");expect("property float nz");next=line();}
    int nf=0;
    if(next!="end_header"){
        nf=size(next,"element face ");
        expect("property list uchar int vertex_indices");expect("end_header");
    }
    if(fs::file_size(path)!=uint64_t(in.tellg())+nv*(normals?24ULL:12ULL)+nf*13ULL)throw runtime_error("Truncated PLY");
    Mesh m;m.file=path;m.points.resize(nv);m.faces.resize(nf);
    if(normals)for(auto &p:m.points){in.read((char*)p.val,12);in.ignore(12);}
    else in.read((char*)m.points.data(),nv*12);
    for(P p:m.points)if(!(p.dot(p)<1e7))throw runtime_error("Invalid vertex");
    for(auto& f:m.faces){
        if(in.get()!=3)throw runtime_error("Expected triangles.");
        in.read((char*)f.val,12);
        for(int v:f.val)if(v<0||v>=nv)throw runtime_error("Invalid face index");
    }
    if(nf)m.countPieces();
    return m;
}
