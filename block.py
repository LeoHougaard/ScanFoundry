# SPDX-License-Identifier: AGPL-3.0-or-later
"""Diagnostic for a rectangular block resting on a planar marker plate."""
import numpy as np


def marker_frame(m):
    if (m.ndim!=2 or m.shape[1]!=3 or len(m)<3 or not np.isfinite(m).all()):
        raise ValueError('Expected finite tracking markers.')
    center=m.mean(0)
    _,s,v=np.linalg.svd(m-center,full_matrices=False)
    if s[1]<1:
        raise ValueError('Markers do not define a plane.')
    normal=v[-1]
    if normal[2]>0:normal=-normal
    x=np.cross([0,1,0],normal)
    if np.linalg.norm(x)<1e-6:x=np.cross([1,0,0],normal)
    x/=np.linalg.norm(x)
    return center,np.stack([x,np.cross(normal,x),normal],axis=1)


def cloud(path,mesh=None,*,full=False,radius=62):
    if hasattr(path,'seek'):path.seek(0)
    with np.load(path,allow_pickle=False) as data:
        if mesh is None:
            poses=data['poses']
            offsets=np.r_[0,data['lengths'].cumsum()]
            pts=data['xyz']
        m=data['markers']
    center,basis=marker_frame(m)
    marker_error=np.percentile(abs((m-center)@basis[:,2]),95)
    if isinstance(mesh,np.ndarray):
        return (mesh-center)@basis,marker_error
    if mesh is not None:
        # Mesh coordinates are already registered in the base scan's frame.
        with mesh.open('rb') as f:
            header=[f.readline(160).strip() for _ in range(10)]
            if (header[:3]!=[b'ply',b'format binary_little_endian 1.0',b'comment INSPIRE 2 mm']
                or header[4:7]!=[b'property float '+axis for axis in (b'x',b'y',b'z')]
                or not header[3].startswith(b'element vertex ') or not header[7].startswith(b'element face ')
                or header[8:]!=[b'property list uchar int vertex_indices',b'end_header']):
                raise ValueError('Expected an Inspire Fusion triangle PLY.')
            n,k=int(header[3].split()[-1]),int(header[7].split()[-1])
            if not (0<n<=12000000 and 0<k<=12000000 and f.tell()+12*n+13*k==mesh.stat().st_size):
                raise ValueError('Invalid mesh size.')
            pts=np.fromfile(f,'<f4',n*3).reshape(-1,3)
            triangles=np.fromfile(f,[('n','u1'),('ids','<i4',(3,))],k)
            ids=triangles['ids']
            if not (np.isfinite(pts).all() and (triangles['n']==3).all() and ids.min()>=0 and ids.max()<n):
                raise ValueError('Invalid mesh geometry.')
            return (pts[np.unique(ids)]-center)@basis,marker_error
    # Sample evenly throughout the pass, independently of the target sizes.
    step=1 if full else max(1,len(poses)//800)
    out=[]
    for i in range(0,len(poses),step):
        p=poses[i]
        a=pts[offsets[i]:offsets[i+1]]
        if full:
            # Keep only the plate and part. Rotate in double precision before
            # reducing the storage of the local millimetre coordinates.
            q=a@(p[:,:3].T.astype(float)@basis)+(p[:,3]-center)@basis
            keep=(q[:,0]**2+q[:,1]**2<radius**2)&(q[:,2]>-2)&(q[:,2]<100)
            out.append(q[keep].astype('f4'))
        else:
            out.append((a@p[:,:3].T+p[:,3]-center)@basis)
    return np.concatenate(out) if out else np.empty((0,3)),marker_error




def plane(points,direction,distance):
    n=direction.copy()
    d=distance
    for width in [1.25,.85,.65]:
        inliers=points[abs(points@n-d)<width]
        if len(inliers)<80:return None
        center=inliers.mean(0)
        cov=(inliers-center).T@(inliers-center)/len(inliers)
        lam,V=np.linalg.eigh(cov)
        n=V[:,0]
        if n@direction<0:n=-n
        if n@direction<.97 or lam[1]<3:return None
        d=n@center
    return n,center,len(inliers),float(np.sqrt(max(0.,lam[0])))


def legacy_measure(path,nominal, radius=62,mesh=None):
    a,plate=cloud(path) if mesh is None else cloud(path,mesh)
    a=a[(np.linalg.norm(a[:,:2],axis=1)<radius)&(a[:,2]>2)&(a[:,2]<100)]
    report=dict(marker_plane_p95_mm=round(float(plate),3),points_in_region=len(a),
                dimensions=[],warnings=[])
    if plate>.5:report['warnings'].append('Marker plane varies by more than 0.5 mm. Check plate and tracking.')
    if len(a)<1500:
        report['warnings'].append('Too few samples above the marker plate.')
        return report
    # Locate the outer silhouette first. Projected density peaks on a drilled
    # block can be interior features. Nominal dimensions never guide the fit.
    from opencv_support import cv2
    x,y=np.floor((a[:,:2]+radius)/1.5).astype(int).T
    h=np.zeros((int(radius*2/1.5)+2,)*2,np.int32)
    np.add.at(h,(x,y),1)
    count,labels=cv2.connectedComponents((h>=3).astype('u1'))
    if count<2:
        report['warnings'].append('No connected footprint.')
        return report
    primary=np.bincount(labels[x,y])[1:].argmax()+1
    mask=cv2.dilate((labels==primary).astype('u1'),np.ones((3,3),'u1'))
    a=a[mask[x,y]>0]
    report['points_in_footprint']=len(a)
    if len(a)<1500:
        report['warnings'].append('Insufficient connected support.')
        return report
    a=a[a[:,2]<np.percentile(a[:,2],95)+1.5]
    sub=a[::max(1,len(a)//18000),:2]
    best=np.inf
    for angle in np.arange(0,90,.25):
        c,s=np.cos(np.radians(angle)),np.sin(np.radians(angle))
        R=np.array([[c,-s],[s,c]])
        lo,hi=np.percentile(sub@R,[.5,99.5],axis=0)
        area=np.prod(hi-lo)
        if area<best:best=area;model=R
    a[:,:2]=a[:,:2]@model
    bounds=np.percentile(a[:,:2],[.5,99.5],axis=0)
    report['trimmed_extents_mm']=np.round(bounds[1]-bounds[0],2).tolist()
    def coverage(face,indices,lower,upper):
        # Fraction of the projected rectangle observed at a 2 mm scale.
        # Holes are included in the denominator, so this is a diagnostic.
        mask=abs((a-face[1])@face[0])<.65
        bins=np.maximum(1,np.ceil((np.array(upper)-lower)/2)).astype(int)
        grid=np.histogramdd(a[mask][:,indices],bins=bins,range=list(zip(lower,upper)))[0]
        return round(100*np.count_nonzero(grid>=2)/grid.size,1)
    for idx,axis in enumerate(np.eye(3)[:2]):
        lo,hi=bounds[:,idx]
        left,right=bounds[:,1-idx]
        top_limit=np.percentile(a[:,2],95)
        inner=a[(a[:,1-idx]>left+1.5)&(a[:,1-idx]<right-1.5)&(a[:,2]<top_limit-1.5)]
        sides=[]
        for edge in (lo,hi):
            h,e=np.histogram(a[:,idx],bins=np.arange(edge-1.5,edge+1.6,.2))
            face=plane(a,axis,e[h.argmax()]+.1)
            if face:
                # A strip along the end of the top or an adjacent wall does
                # not establish a face. Require excess density inside the rim.
                delta=(inner-face[1])@face[0]
                if edge==hi:delta=-delta
                votes=np.count_nonzero(abs(delta)<.8)
                background=np.count_nonzero((delta>1.6)&(delta<3.2))
                if votes<max(60,1.5*background):face=None
            if face and (abs(face[1][idx]-edge)>1.5 or face[0]@axis<.995
                         or face[2]<max(100,len(a)*.004)):
                face=None
            sides.append(face)
        side_a,side_b=sides
        if not side_a or not side_b or side_a[0]@side_b[0]<.997:
            report['warnings'].append('Missing or nonparallel side pair '+str(idx+1))
            continue
        n=side_a[0]+side_b[0];n/=np.linalg.norm(n)
        span=abs((side_a[1]-side_b[1])@n)
        report['dimensions'].append(dict(kind='opposing faces',mm=round(float(span),3),
          observed_grid_pct=[coverage(p,[1-idx,2],[left,2],[right,top_limit]) for p in sides],
          support=[p[2] for p in (side_a,side_b)],rms_mm=[round(p[3],3) for p in (side_a,side_b)]))
    hist=np.bincount((a[:,2]*2).astype(int),minlength=200)
    z=np.arange(200)*.5+.25
    candidates=np.where((hist>max(100,hist.max()*.15))&(z>8)&(z>np.percentile(a[:,2],80)-2))[0]
    if len(candidates):
        peak=candidates[np.argmax(hist[candidates])]
        top=plane(a,np.array([0.,0.,1.]),z[peak])
        if top:
            report['dimensions'].append(dict(kind='top to marker plane',mm=round(float(top[1][2]),3),
                observed_grid_pct=[coverage(top,[0,1],bounds[0],bounds[1])],
                support=[top[2]],rms_mm=[round(top[3],3)]))
    dims=report['dimensions']
    if any(v<50 for d in dims for v in d['observed_grid_pct']):
        report['warnings'].append('Sparse face coverage. A fit can follow hole rims or chamfers. Check the flat surfaces.')
    if len(dims)==3:
        report['warnings'].append('Diagnostic plane fits only. Check calibration and coverage before using dimensions.')
        dims.sort(key=lambda d:d['mm'])
        for item,value in zip(dims,sorted(nominal)):
            item.update(reference_mm=value,difference_mm=round(item['mm']-value,3))
        report['warnings'].append('Height assumes the marker surface is flush with the block base. No underside observed.')
    else:report['warnings'].append('Incomplete face coverage. No reference assignment.')
    return report


def _patches(xy,z,spacing=1.2,min_points=3):
    """Give a unit of surface area one vote, even at a very bright rim."""
    if not len(z):
        return np.empty((0,2)),np.empty(0),np.empty(0),np.empty(0,int)
    uv=np.floor(xy/spacing).astype(np.int64)
    key=uv[:,0]*(np.ptp(uv[:,1])+1)+uv[:,1]
    # Sort by site, then height. Interpolate the quartiles without an
    # allocation or a Python call per occupied site.
    order=np.lexsort((z,key))
    begin=np.r_[0,np.flatnonzero(np.diff(key[order]))+1]
    count=np.diff(np.r_[begin,len(z)])
    valid=count>=min_points
    xy=np.add.reduceat(xy[order].astype(float),begin,axis=0)[valid]
    count=count[valid]
    begin=begin[valid]
    h=z[order]
    def quantile(q):
        rank=(count-1)*q
        i=begin+rank.astype(int)
        return h[i]+(rank%1)*(h[i+((rank%1)>0)]-h[i])
    return xy/count[:,None],quantile(.5),quantile(.75)-quantile(.25),count


def _fit(a,z,initial,width=.16):
    """Bound the influence of outliers, then narrow the residual scale in mm."""
    coef=np.asarray(initial,dtype=float)
    for k in range(14):
        res=z-a@coef
        weights=(1+(res/max(width,.5*.75**k))**2)**-2
        normal=a.T@(weights[:,None]*a)
        if np.linalg.cond(normal)>1e10:return None
        step=np.linalg.solve(normal,a.T@(weights*res))
        coef+=step
        if k>=6 and abs(step).max()<1e-6:break
    return coef


def _footprint(points,radius,report):
    from opencv_support import cv2
    a=points[(points[:,2]>2)&(points[:,2]<100)&
             (points[:,0]**2+points[:,1]**2<radius**2)]
    report['points_in_region']=len(a)
    if len(a)<1500:
        report['warnings'].append('Too few samples above the marker plate.')
        return
    x,y=np.floor((a[:,:2]+radius)/1.5).astype(int).T
    h=np.zeros((int(radius*2/1.5)+2,)*2,np.int32)
    np.add.at(h,(x,y),1)
    # Reject isolated reflections, retaining the primary connected footprint.
    threshold=max(3,min(16,len(a)//35000))
    count,labels=cv2.connectedComponents((h>=threshold).astype('u1'))
    if count<2:
        report['warnings'].append('No connected footprint.')
        return
    primary=np.bincount(labels[x,y])[1:].argmax()+1
    mask=cv2.dilate((labels==primary).astype('u1'),np.ones((3,3),'u1'))
    a=a[mask[x,y]>0].astype(float)
    report['points_in_footprint']=len(a)
    if len(a)<1500:
        report['warnings'].append('Insufficient connected support.')
        return
    a=a[a[:,2]<np.percentile(a[:,2],95)+1.5]
    if len(a)<1500:
        report['warnings'].append('Unstable upper surface.')
        return
    sub=a[::max(1,len(a)//24000),:2]
    best=np.inf
    for angle in np.arange(0,90,.25):
        c,s=np.cos(np.radians(angle)),np.sin(np.radians(angle))
        r=np.array([[c,-s],[s,c]])
        lo,hi=np.percentile(sub@r,[.5,99.5],axis=0)
        area=np.prod(hi-lo)
        if area<best:best,rot=area,r
    a[:,:2]=a[:,:2]@rot
    lo,hi=np.percentile(a[:,:2],[.5,99.5],axis=0)
    top=float(np.percentile(a[:,2],96))
    center=np.r_[.5*(hi+lo),.5*top]
    half=np.r_[.5*(hi-lo),.5*top]
    report['trimmed_extents_mm']=np.round(hi-lo,2).tolist()
    if min(half)<4:
        report['warnings'].append('The block check needs a footprint and height of at least 8 mm.')
        return
    return a-center,center,rot,half


def _support(points,markers,center,rot,half,radius):
    """Estimate visible material surrounding the part in the marker frame."""
    diag={'usable':False,'source':'registered scan','excluded_marker_radius_mm':5.5}
    valid=(abs(points[:,2])<1.35)&(points[:,0]**2+points[:,1]**2<(radius*.95)**2)
    p=points[valid]
    # A quantized mask avoids O(raw points * markers) distance tests.
    if len(markers) and len(p):
        from opencv_support import cv2
        factor=4
        edge=int(np.ceil(radius*factor))
        image=np.ones((2*edge+1,2*edge+1),'u1')
        for point in markers:
            pos=tuple(np.rint(point[:2]*factor+edge).astype(int))
            cv2.circle(image,pos,22,0,-1)
        i,j=np.rint(p[:,:2]*factor+edge).astype(int).T
        p=p[image[j,i]>0]
    xy=p[:,:2]@rot-center[:2]
    edge=np.maximum(abs(xy)-half[:2],0)
    dist2=(edge**2).sum(axis=1)
    take=(dist2>2**2)&(dist2<24**2)
    xy,z,iqr,n=_patches(xy[take],p[take,2],min_points=3)
    good=iqr<.35
    xy,z=xy[good],z[good]
    diag['candidate_patches']=len(z)
    if len(z)<60:
        diag['reason']='Too few patches outside the part and marker discs.'
        return diag
    a=np.c_[xy,np.ones(len(z))]
    coef=_fit(a,z,[0,0,np.median(z)],.17)
    if coef is None:
        diag['reason']='The observed support is too narrow.'
        return diag
    residual=abs(z-a@coef)
    inliers=residual<.25
    sectors=np.floor((np.arctan2(xy[:,1],xy[:,0])+np.pi)*4/np.pi).astype(int)%8
    covered=int(np.sum(np.bincount(sectors[inliers],minlength=8)>=6))
    diag.update(center_z_mm=round(float(coef[2]),4),
                tilt_deg=round(float(np.rad2deg(np.arctan(np.linalg.norm(coef[:2])))),3),
                inlier_patches=int(inliers.sum()),sectors_of_8=covered,
                median_residual_mm=round(float(np.median(residual)),3))
    if (inliers.sum()<65 or inliers.mean()<.65 or covered<6 or
            np.median(residual)>.15 or np.linalg.norm(coef[:2])>.025 or abs(coef[2])>1.1):
        diag['reason']='The surrounding surface is sparse, uneven or not level with the marker plate.'
        return diag
    diag['usable']=True
    return diag


def _face(a,half,axis,sign):
    other=[k for k in range(3) if k!=axis]
    keep=(abs(a[:,other[0]])<half[other[0]]-1.5)&(abs(a[:,other[1]])<half[other[1]]-1.5)
    depth=half[axis]-a[:,axis]*sign
    close=keep&(abs(depth)<1.35)
    # A chamfer, top-edge sliver or interior partition is not an end face.
    if close.sum()<max(80,1.5*np.count_nonzero(keep&(depth>1.7)&(depth<3.4))):
        return
    p=a[close]
    xy,z,iqr,n=_patches(p[:,other],p[:,axis])
    ok=iqr<.35
    xy,z,n=xy[ok],z[ok],n[ok]
    if len(z)<18:return
    offsets=np.insert(xy,axis,0,axis=1)
    slopes=np.cross(offsets,np.eye(3)[axis])
    independent=np.c_[xy,np.ones(len(z))]
    fit=_fit(independent,z,[0,0,np.median(z)])
    if fit is None or np.linalg.norm(fit[:2])>.065:return
    agree=abs(z-independent@fit)<.25
    if agree.sum()<15:return
    spread=np.linalg.eigvalsh(np.cov(xy[agree].T))
    if spread[0]<min(3.,.05*min(half[other])**2):return
    return dict(slopes=slopes,z=z,n=n,axis=axis,sign=sign,
                fit=fit,area=float(4*np.prod(half[other]-1.5)))


def _joint(faces,report):
    # A cuboid has a common orientation. Fit its offsets freely and share
    # only the three small angular corrections, without a size constraint.
    # The independent fits above also let us reject a taper or a false wall.
    used=[]
    for k in range(2):
        pair=faces[k*2:k*2+2]
        if any(p is None for p in pair):
            report['warnings'].append('Missing or weak opposing faces on axis '+str(k+1)+'.')
        elif np.linalg.norm(pair[0]['fit'][:2]-pair[1]['fit'][:2])>.045:
            report['warnings'].append('Opposing faces appear to taper on axis '+str(k+1)+'.')
        else:used.extend(pair)
    if faces[4] is not None:used.append(faces[4])
    else:report['warnings'].append('No reliable top face.')
    if not used:return
    # An unobserved rotation around a single measured axis is immaterial.
    variable=[k for k in range(3) if any(p['axis']!=k for p in used)]
    m=len(used)
    arrays=[];start=[]
    for i,p in enumerate(used):
        rows=np.zeros((len(p['z']),m+len(variable)))
        rows[:,i]=1
        rows[:,m:]=p['slopes'][:,variable]
        arrays.append(rows)
        start.append(p['fit'][-1])
    sol=_fit(np.concatenate(arrays),np.concatenate([p['z'] for p in used]),
             start+[0.]*len(variable))
    if sol is None or np.linalg.norm(sol[m:])>.065:
        report['warnings'].append('No stable rectangular orientation.')
        return
    omega=np.zeros(3)
    omega[variable]=sol[m:]
    for i,(p,rows) in enumerate(zip(used,arrays)):
        # Divide by the normal length to obtain a perpendicular span.
        length=np.sqrt(1+omega@omega-omega[p['axis']]**2)
        delta=(p['z']-rows@sol)/length
        inlier=abs(delta)<.25
        if inlier.sum()<15 or abs(sol[i]-p['fit'][-1])>.3:continue
        p.update(offset=float(sol[i]),normal_length=float(length),
                 slopes=np.cross(np.eye(3)[p['axis']],omega),
                 support=int(p['n'][inlier].sum()),sites=int(inlier.sum()),
                 coverage=round(min(100.,144*inlier.sum()/p['area']),1),
                 rms=round(float(np.sqrt(np.mean(delta[inlier]**2))),3))
    report['orientation_adjustment_deg']=np.round(np.rad2deg(omega),3).tolist()


def _dimension(kind,mm,faces):
    return dict(kind=kind,mm=round(float(mm),3),
                support=[p['support'] for p in faces],
                patches=[p['sites'] for p in faces],
                observed_grid_pct=[float(p['coverage']) for p in faces],
                rms_mm=[p['rms'] for p in faces])


def measure(path,nominal,radius=62,mesh=None,*,method='faces',base='auto'):
    if method not in ('legacy','faces') or base not in ('markers','support','auto'):
        raise ValueError('Unknown block fit or base reference.')
    if not np.isfinite(radius) or not 1<=radius<=250:
        raise ValueError('Radius must be between 1 and 250 mm.')
    if len(nominal)!=3 or not all(np.isfinite(v) and v>0 for v in nominal):
        raise ValueError('Provide three finite positive reference dimensions in mm.')
    if method=='legacy':
        if base=='support':raise ValueError('The legacy fit uses the marker plane.')
        return dict(method='legacy',**legacy_measure(path,nominal,radius,mesh))
    raw,plate=cloud(path,full=True,radius=radius)
    points=raw if mesh is None else cloud(path,mesh)[0]
    report=dict(method='faces',geometry='registered scan' if mesh is None else 'mesh',
                marker_plane_p95_mm=round(float(plate),3),dimensions=[],warnings=[],
                patch_mm=1.2,underside_observed=False)
    warn=report['warnings'].append
    if plate>.5:warn('Marker plane varies by more than 0.5 mm. Check plate and tracking.')
    result=_footprint(points,radius,report)
    if result is None:return report
    a,center,rot,half=result
    markers=np.empty((0,3))
    if path is not None:
        if hasattr(path,'seek'):path.seek(0)
        with np.load(path,allow_pickle=False) as data:m=data['markers']
        origin,basis=marker_frame(m)
        markers=(m-origin)@basis
    support=_support(raw,markers,center,rot,half,radius)
    report['support_plane']=support
    faces=[_face(a,half,k,s) for k,s in [(0,-1),(0,1),(1,-1),(1,1),(2,1)]]
    _joint(faces,report)
    dims=report['dimensions']
    for k in range(2):
        pair=faces[2*k:2*k+2]
        if any(p is None or 'offset' not in p for p in pair):continue
        mm=(pair[1]['offset']-pair[0]['offset'])/pair[0]['normal_length']
        dims.append(_dimension('opposing faces',mm,pair))
    top=faces[4]
    if top is not None and 'offset' in top:
        # A row of recessed side holes can look planar when the upper face
        # was not captured. Check the rest of the footprint against the fit.
        above=a[:,2]-a@top['slopes']-top['offset']
        if top['coverage']<6 or np.count_nonzero(above>.85)>.01*len(a):
            warn('Insufficient evidence for a top above the side walls. Height withheld.')
            top=None
    if top is not None and 'offset' in top:
        z=center[2]+top['offset']
        report['top_to_markers_mm']=round(float(z),3)
        if base!='markers' and support['usable']:
            # The support is observed outside the footprint and extended
            # to its centre. It is not a measurement of the hidden bottom.
            height=(z-support['center_z_mm'])/top['normal_length']
            dims.append(_dimension('top to surrounding support',height,[top]))
            warn('Height assumes the block rests directly on the fitted surrounding surface. Underside not observed.')
        elif base=='support':
            warn('Support not established. Height withheld.')
        else:
            dims.append(_dimension('top to marker plane',z,[top]))
            warn('Height assumes the marker plane is flush with the base. Underside not observed.')
    if any(v<25 for d in dims for v in d['observed_grid_pct']):
        warn('Sparse flat areas. Rims and chamfers can still bias these dimensions.')
    if len(dims)==3:
        dims.sort(key=lambda d:d['mm'])
        # References enter the calculation only after all fits are finished.
        for d,reference in zip(dims,sorted(nominal)):
            d.update(reference_mm=reference,difference_mm=round(d['mm']-reference,3))
        warn('Diagnostic only. Fit residuals do not include systematic errors or unknown base contact.')
    else:warn('Incomplete face coverage. No reference assignment.')
    return report
