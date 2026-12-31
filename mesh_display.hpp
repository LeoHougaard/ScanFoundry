// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"
#include "relief_light.hpp"
#include <d3d11.h>
#include <d3dcompiler.h>
#include <wrl/client.h>
#pragma comment(lib,"d3d11.lib")
#pragma comment(lib,"d3dcompiler.lib")

// Render the actual indexed mesh, including its open boundaries, on the
// display adapter. Geometry is uploaded once. The GDI window consumes a
// BGRA image and a depth map in the same coordinates as CPU picking.
struct MeshDisplay {
    // A standalone PLY has neither scanner rays nor a reference plate.
    // Use area moments, so many tiny triangles in one corner cannot drag
    // the opening angle toward it. This never changes the file axes.
    static M home(const Cloud& vertices,const vector<cv::Vec3i>& faces,V& vertical){
        const size_t stride=1+faces.size()/50000;
        vector<V> normals;normals.reserve(faces.size()/stride+1);
        V first{},normalSum{};M second=M::zeros();
        double mass=0,volume=0;
        for(size_t i=0;i<faces.size();i+=stride){
            auto f=faces[i];
            V a(vertices[f[0]]),b(vertices[f[1]]),c(vertices[f[2]]);
            V n=(b-a).cross(c-a),s=a+b+c;
            double area=length(n);
            if(area<1.e-12)continue;
            normals.push_back(n);normalSum+=n;mass+=area;
            first+=s*(area/3.);volume+=n.dot(s)/3.;
            second+=(a*a.t()+b*b.t()+c*c.t()+s*s.t())*(area/12.);
        }
        if(mass<=1.e-8)return M::eye();
        V mean=first*(1./mass),extent;M axes;
        if(!cv::eigen(second*(1./mass)-mean*mean.t(),extent,axes)||extent[1]<=1.e-8)
            return M::eye();
        auto axis=[&](int i){return V(axes(i,0),axes(i,1),axes(i,2));};
        V x=axis(0),up=axis(1),scannerUp(0,-1,-1);
        if(extent[2]>.07*extent[1]&&abs(axis(2).dot(scannerUp))>abs(up.dot(scannerUp)))
            up=axis(2);
        if(up.dot(scannerUp)<0)up=-up;
        // Refine the vertical on parts that have a broad almost-flat face.
        V flat{};
        for(auto n:normals){
            double d=n.dot(up)/length(n),d2=d*d,d4=d2*d2;
            flat+=n*(d4*d4*d2*d);
        }
        if(length(flat)>.055*mass)up=cv::normalize(flat);
        V across=cv::normalize(up.cross(x));
        if(length(across)<.99)return M::eye();
        vertical=up;
        x=across.cross(up);
        double slope=extent[1]>.24*extent[0]?.47:.95;
        double sign=volume<normalSum.dot(mean)?-1.:1.;
        M best=M::eye();double score=-1;
        for(double side:{-1.,1.})for(double end:{-1.,1.}){
            V eye=cv::normalize(x*(end*.40)+across*(side*.90)+up*slope);
            double area=0;
            for(auto n:normals)area+=max(0.,sign*eye.dot(n));
            if(area<=score)continue;
            score=area;
            V right=cv::normalize(up.cross(eye)),down=right.cross(eye);
            best=M(right[0],right[1],right[2],down[0],down[1],down[2],-eye[0],-eye[1],-eye[2]);
        }
        return best;
    }
    template<class T>using Ptr=Microsoft::WRL::ComPtr<T>;
    Ptr<ID3D11Device> device;
    Ptr<ID3D11DeviceContext> ctx;
    Ptr<ID3D11VertexShader> vs;
    Ptr<ID3D11PixelShader> ps;
    Ptr<ID3D11InputLayout> layout;
    Ptr<ID3D11RasterizerState> raster;
    Ptr<ID3D11Buffer> vertices,indices,params;
    struct Target {
        int w=0,h=0;
        Ptr<ID3D11Texture2D> color,z,pixels,depth;
        Ptr<ID3D11RenderTargetView> render;
        Ptr<ID3D11DepthStencilView> test;
    } still,motion;
    struct Vertex {P position,normal;float relief;};
    static_assert(sizeof(Vertex)==28&&sizeof(cv::Vec3i)==12);
    bool reliefUploaded=false;
    float radius=1;
    bool unavailable=false;
    string error;
    static void require(HRESULT hr){
        if(FAILED(hr))throw runtime_error("Direct3D error "+to_string(long(hr)));
    }
    void clear(){
        if(ctx)ctx->ClearState();
        vertices.Reset();indices.Reset();
        radius=1;reliefUploaded=false;
    }
    void init(){
        D3D_FEATURE_LEVEL level=D3D_FEATURE_LEVEL_11_0;
        require(D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,0,
            &level,1,D3D11_SDK_VERSION,&device,nullptr,&ctx));
        static constexpr char src[]=R"HLSL(
            cbuffer View : register(b0) {
                float4 X, Y, Z, K;
            };
            struct Screen {
                float4 position : SV_POSITION;
                float3 normal : NORMAL;
                float3 eye : TEXCOORD;
                float relief : TEXCOORD1;
            };
            Screen project(float3 posIn : POSITION, float3 normal : NORMAL, float relief : TEXCOORD1) {
                Screen o;
                float4 p=float4(posIn,1);
                o.eye=float3(dot(X,p),dot(Y,p),dot(Z,p));
                o.position=float4(o.eye*K.xyz+float3(-1,1,.5),1);
                o.normal=float3(dot(X.xyz,normal),dot(Y.xyz,normal),dot(Z.xyz,normal));
                o.relief=relief;
                return o;
            }
            float4 shade(Screen i) : SV_TARGET {
                float3 geom=normalize(cross(ddx(i.eye),ddy(i.eye)));
                float3 n=dot(i.normal,i.normal)>.02 ? normalize(i.normal) : geom;
                if(dot(n,geom)<0)geom=-geom;
                n=dot(n,geom)<.66 ? geom : normalize(lerp(n,geom,.16));
                float facing=n.z>0 ? -1 : 1;
                n*=facing;
                float3 light=normalize(float3(-.43,-.66,-.75));
                float diffuse=saturate(dot(light,n));
                float fill=saturate(dot(n,normalize(float3(.8,.3,-.2))));
                float spec=pow(saturate(dot(n,normalize(light+float3(0,0,-1)))),32);
                float3 color=float3(.63,.81,.9)*(.27+.63*diffuse+.19*fill)+.12*spec;
                if(K.w>0){
                    float level=.33+.31*diffuse+.085*fill+.05*spec+.395*facing*i.relief;
                    color=float3(.90,.96,1)*clamp(level,.08,1);
                }
                return float4(color,1);
            }
        )HLSL";
        auto compile=[](const char *name,const char *target){
            Ptr<ID3DBlob> shader,err;
            HRESULT hr=D3DCompile(src,sizeof(src)-1,"Inspire Fusion",nullptr,nullptr,name,target,
                D3DCOMPILE_OPTIMIZATION_LEVEL3,0,&shader,&err);
            if(FAILED(hr)&&err)throw runtime_error(static_cast<char*>(err->GetBufferPointer()));
            require(hr);return shader;
        };
        auto v=compile("project","vs_5_0"),p=compile("shade","ps_5_0");
        require(device->CreateVertexShader(v->GetBufferPointer(),v->GetBufferSize(),nullptr,&vs));
        require(device->CreatePixelShader(p->GetBufferPointer(),p->GetBufferSize(),nullptr,&ps));
        D3D11_INPUT_ELEMENT_DESC fmt[]={
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,0,D3D11_INPUT_PER_VERTEX_DATA,0},
            {"NORMAL",0,DXGI_FORMAT_R32G32B32_FLOAT,0,12,D3D11_INPUT_PER_VERTEX_DATA,0},
            {"TEXCOORD",1,DXGI_FORMAT_R32_FLOAT,0,24,D3D11_INPUT_PER_VERTEX_DATA,0}};
        require(device->CreateInputLayout(fmt,3,v->GetBufferPointer(),v->GetBufferSize(),&layout));
        D3D11_RASTERIZER_DESC rs{};
        rs.FillMode=D3D11_FILL_SOLID;rs.CullMode=D3D11_CULL_NONE;rs.DepthClipEnable=TRUE;
        require(device->CreateRasterizerState(&rs,&raster));
        D3D11_BUFFER_DESC b{};b.BindFlags=D3D11_BIND_CONSTANT_BUFFER;b.ByteWidth=64;
        require(device->CreateBuffer(&b,nullptr,&params));
    }
    void upload(const Cloud& points,const vector<cv::Vec3i>& faces,const ReliefLight* light){
        vector<Vertex> data(points.size());
        float r2=1.f;
        for(size_t i=0;i<points.size();i++){
            data[i].position=points[i];r2=max(r2,points[i].dot(points[i]));
            data[i].relief=light?light->value[i]:0.f;
        }
        radius=sqrt(r2);
        for(auto f:faces){
            auto a=points[f[0]];
            P n=(points[f[1]]-a).cross(points[f[2]]-a);
            for(int i:f.val)data[i].normal+=n;
        }
        for(auto &v:data)v.normal*=1.f/sqrt(max(1.e-18f,v.normal.dot(v.normal)));
        auto buffer=[&](UINT type,const void* src,size_t bytes,ID3D11Buffer** dest){
            D3D11_BUFFER_DESC b{};b.BindFlags=type;b.ByteWidth=UINT(bytes);b.Usage=D3D11_USAGE_IMMUTABLE;
            D3D11_SUBRESOURCE_DATA d{};d.pSysMem=src;require(device->CreateBuffer(&b,&d,dest));
        };
        buffer(D3D11_BIND_VERTEX_BUFFER,data.data(),data.size()*sizeof(Vertex),&vertices);
        buffer(D3D11_BIND_INDEX_BUFFER,faces.data(),faces.size()*sizeof(cv::Vec3i),&indices);
        reliefUploaded=light!=nullptr;
    }
    void prepare(Target& t,int w,int h,bool moving){
        if(t.w==w&&t.h==h)return;
        ctx->OMSetRenderTargets(0,nullptr,nullptr);t=Target{};
        D3D11_TEXTURE2D_DESC desc{};
        desc.Width=w;desc.Height=h;desc.MipLevels=desc.ArraySize=desc.SampleDesc.Count=1;
        desc.Format=DXGI_FORMAT_B8G8R8A8_UNORM;desc.BindFlags=D3D11_BIND_RENDER_TARGET;
        require(device->CreateTexture2D(&desc,nullptr,&t.color));
        require(device->CreateRenderTargetView(t.color.Get(),nullptr,&t.render));
        desc.Format=DXGI_FORMAT_R32_TYPELESS;desc.BindFlags=D3D11_BIND_DEPTH_STENCIL;
        require(device->CreateTexture2D(&desc,nullptr,&t.z));
        D3D11_DEPTH_STENCIL_VIEW_DESC dsv{};
        dsv.Format=DXGI_FORMAT_D32_FLOAT;dsv.ViewDimension=D3D11_DSV_DIMENSION_TEXTURE2D;
        require(device->CreateDepthStencilView(t.z.Get(),&dsv,&t.test));
        desc.BindFlags=0;desc.Usage=D3D11_USAGE_STAGING;desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
        if(!moving)require(device->CreateTexture2D(&desc,nullptr,&t.depth));
        desc.Format=DXGI_FORMAT_B8G8R8A8_UNORM;
        require(device->CreateTexture2D(&desc,nullptr,&t.pixels));
        t.w=w;t.h=h;
    }
    bool draw(cv::Mat& color,cv::Mat& depth,const Cloud& points,const vector<cv::Vec3i>& faces,
              const M& rot,double scale,V offset,bool moving,const ReliefLight* light=nullptr){
        if(unavailable)return false;
        try{
            if(!device)init();
            if(light&&!reliefUploaded&&vertices)clear();
            if(!vertices)upload(points,faces,light);
            Target& t=moving?motion:still;
            prepare(t,color.cols,color.rows,moving);
            float span=2.1f*(radius+float(abs(offset[2]/scale))+1.f);
            float pose[4][4]{};
            for(int i=0;i<3;i++){
                for(int j=0;j<3;j++)pose[i][j]=float(rot(i,j));
                pose[i][3]=float(offset[i]/scale);
            }
            pose[3][0]=float(2*scale/t.w);pose[3][1]=float(-2*scale/t.h);pose[3][2]=1.f/span;
            pose[3][3]=light?1.f:0.f;
            ctx->UpdateSubresource(params.Get(),0,nullptr,pose,0,0);
            D3D11_VIEWPORT vp{0,0,float(t.w),float(t.h),0,1};
            ctx->RSSetViewports(1,&vp);ctx->RSSetState(raster.Get());
            ctx->OMSetRenderTargets(1,t.render.GetAddressOf(),t.test.Get());
            const float bg[]={18.f/255,24.f/255,32.f/255,1.f};
            ctx->ClearRenderTargetView(t.render.Get(),bg);
            ctx->ClearDepthStencilView(t.test.Get(),D3D11_CLEAR_DEPTH,1,0);
            UINT stride=sizeof(Vertex),zero=0;
            ctx->IASetInputLayout(layout.Get());ctx->IASetVertexBuffers(0,1,vertices.GetAddressOf(),&stride,&zero);
            ctx->IASetIndexBuffer(indices.Get(),DXGI_FORMAT_R32_UINT,0);
            ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ctx->VSSetShader(vs.Get(),nullptr,0);ctx->VSSetConstantBuffers(0,1,params.GetAddressOf());
            ctx->PSSetShader(ps.Get(),nullptr,0);ctx->PSSetConstantBuffers(0,1,params.GetAddressOf());
            ctx->DrawIndexed(UINT(3*faces.size()),0,0);
            ctx->CopyResource(t.pixels.Get(),t.color.Get());
            if(!moving)ctx->CopyResource(t.depth.Get(),t.z.Get());
            D3D11_MAPPED_SUBRESOURCE map{};
            require(ctx->Map(t.pixels.Get(),0,D3D11_MAP_READ,0,&map));
            for(int y=0;y<t.h;y++)memcpy(color.ptr(y),(BYTE*)map.pData+size_t(y)*map.RowPitch,t.w*4);
            ctx->Unmap(t.pixels.Get(),0);
            if(!moving){
                depth.create(t.h,t.w,CV_32F);
                require(ctx->Map(t.depth.Get(),0,D3D11_MAP_READ,0,&map));
                for(int y=0;y<t.h;y++){
                    auto src=(const float*)((BYTE*)map.pData+size_t(y)*map.RowPitch);
                    auto dst=depth.ptr<float>(y);
                    for(int x=0;x<t.w;x++)dst[x]=src[x]>=1?1.e6f:(src[x]-.5f)*float(scale)*span;
                }
                ctx->Unmap(t.depth.Get(),0);
            }
            return true;
        }catch(const exception& e){
            error=e.what();unavailable=true;clear();still=Target{};motion=Target{};
            return false;
        }
    }
};
