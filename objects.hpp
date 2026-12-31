// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
struct ObjectSetting {
    const char *id,*title,*hint;
    bool metal;
    int crop,grid;
    float support;
    int estimator=0;
    double confidence=0;
    bool detail=false;
};
inline constexpr const char *estimatorNames[]={"standard","robust","incidence","balanced"};
inline constexpr ObjectSetting objects[]={
    {"general","Everyday part","Free movement. Keep the part and markers together.",false,4,1,2,3,1,true},
    {"small","Small part","Center one part on the plate. Keep the marker ring visible.",false,3,0,1.5f,2,.5,true},
    {"metal","Machined metal","Faint returns enabled. Tilt the scanner to cover shiny faces.",true,3,1,1,3,1,true},
    {"dark","Dark surface","High sensitivity. Move slowly to fill sparse areas.",true,1,2,1.5f,0,0,true},
    {"multiple","Several parts","Keep separate objects on the plate together. No footprint filter.",false,1,1,1.5f},
    {"large","Large object","No plate crop. Keep the markers attached to the object.",false,0,3,2}
};
inline constexpr double gridSpacing[]={.12,.20,.35,.50};
inline int objectIndex(string name){
    for(int i=0;i<int(size(objects));i++)if(name==objects[i].id)return i;
    throw runtime_error("Unknown object. Choose general, small, metal, dark, multiple or large.");
}
