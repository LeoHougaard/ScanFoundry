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
    {"dark","Dark surface","One dark part. Move slowly to fill sparse areas.",true,3,1,1.5f,3,.5,true},
    {"multiple","Several parts","Keep separate objects on the plate together. No footprint filter.",false,1,1,1.5f},
    {"large","Large object","No plate crop. Keep the markers attached to the object.",false,0,3,2}
};
inline constexpr double gridSpacing[]={.12,.20,.35,.50};
// Preserve recorded object IDs and the manual Review recipes. Scan setup
// only needs scene size and framing. Finishes can vary within one part.
inline constexpr int scanChoices[]={0,1,4,5};
// A detail target is a lateral width, separate from the grid pitch, the
// depth of an engraving and any claim of measurement accuracy.
inline constexpr double featureWidths[]={0,.30,.50,.80,1.20};
inline int featureIndex(double mm){
    for(int i=0;i<int(size(featureWidths));i++)if(featureWidths[i]==mm)return i;
    throw runtime_error("Choose a feature width of 0.30, 0.50, 0.80 or 1.20 mm, or 0 for Auto.");
}
inline double featureWidth(const string& text){
    size_t used=0;
    double mm=stod(text,&used);
    if(used!=text.size())throw runtime_error("Expected a detail width in millimeters.");
    return featureWidths[featureIndex(mm)];
}
inline int featureGrid(int pitch,double mm){
    while(mm>0&&pitch>0&&gridSpacing[pitch]*2>mm)--pitch;
    return pitch;
}
inline int objectIndex(string name){
    for(int i=0;i<int(size(objects));i++)if(name==objects[i].id)return i;
    throw runtime_error("Unknown object. Choose general, small, metal, dark, multiple or large.");
}
