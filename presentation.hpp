// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <d3d11.h>
#include <dxgi1_2.h>
#include <dcomp.h>
#include <wrl/client.h>
#pragma comment(lib,"dcomp.lib")

// The review and live panes share one opaque, double-buffered visual.
// Only a completed pane enters the compositor. Keep buttons and the rest
// of the desktop on their usual GDI path, outside the swap chain.
struct ViewPresenter {
    template<class T>using Ptr=Microsoft::WRL::ComPtr<T>;
    Ptr<ID3D11Device> gpu;
    Ptr<ID3D11DeviceContext> context;
    Ptr<IDCompositionDevice> compositor;
    Ptr<IDCompositionTarget> target;
    Ptr<IDCompositionVisual> visual;
    Ptr<IDXGISwapChain1> chain;
    RECT pane{};
    HRESULT error=S_OK;
    bool attached=false;
    void clear(){
        if(attached){target->SetRoot(nullptr);compositor->Commit();}
        attached=false;pane={};
        visual.Reset();target.Reset();chain.Reset();compositor.Reset();
        context.Reset();gpu.Reset();
    }
    static void require(HRESULT result){if(FAILED(result))throw result;}
    void create(HWND win,int w,int h){
        require(D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,D3D11_CREATE_DEVICE_BGRA_SUPPORT,
                                  nullptr,0,D3D11_SDK_VERSION,&gpu,nullptr,&context));
        Ptr<IDXGIDevice1> dxgi;
        require(gpu.As(&dxgi));
        require(dxgi->SetMaximumFrameLatency(1));
        Ptr<IDXGIAdapter> adapter;Ptr<IDXGIFactory2> factory;
        require(dxgi->GetAdapter(&adapter));
        require(adapter->GetParent(IID_PPV_ARGS(&factory)));
        DXGI_SWAP_CHAIN_DESC1 d{};
        d.Width=w;d.Height=h;d.Format=DXGI_FORMAT_B8G8R8A8_UNORM;
        d.SampleDesc.Count=1;d.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT;
        d.BufferCount=2;d.Scaling=DXGI_SCALING_STRETCH;
        d.SwapEffect=DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL;
        d.AlphaMode=DXGI_ALPHA_MODE_IGNORE;
        require(factory->CreateSwapChainForComposition(gpu.Get(),&d,nullptr,&chain));
        require(DCompositionCreateDevice(dxgi.Get(),IID_PPV_ARGS(&compositor)));
        require(compositor->CreateTargetForHwnd(win,FALSE,&target));
        require(compositor->CreateVisual(&visual));
        require(visual->SetContent(chain.Get()));
    }
    bool show(HWND win,RECT area,const BYTE* pixels,int stride){
        if(FAILED(error))return false;
        try{
            int w=area.right-area.left,h=area.bottom-area.top;
            if(!chain)create(win,w,h);
            else if(w!=pane.right-pane.left||h!=pane.bottom-pane.top)
                require(chain->ResizeBuffers(2,w,h,DXGI_FORMAT_UNKNOWN,0));
            Ptr<ID3D11Texture2D> frame;
            require(chain->GetBuffer(0,IID_PPV_ARGS(&frame)));
            context->UpdateSubresource(frame.Get(),0,nullptr,pixels,stride,0);
            require(chain->Present(1,0));
            if(!attached||!EqualRect(&area,&pane)){
                require(visual->SetOffsetX(float(area.left)));
                require(visual->SetOffsetY(float(area.top)));
                if(!attached)require(target->SetRoot(visual.Get()));
                require(compositor->Commit());
                attached=true;pane=area;
            }
            return true;
        }catch(HRESULT failure){
            error=failure;clear();return false;
        }
    }
};
