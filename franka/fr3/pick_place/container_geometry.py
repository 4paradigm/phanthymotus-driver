"""Measure a selected, approximately planar container opening in saved RGB-D.

No class names or saved container heights are used. Unsupported outlines or
depth coverage fail before transfer motion rather than guessing a rim height.
"""
import numpy as np

from .geometry import transform


def opening_outline(image, hint):
    """Find the surrounding box even if the hint lands on an item inside it."""
    import cv2
    h, w = image.shape[:2]
    sx, sy = hint
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).astype(float)
    candidates, seen = [], set()
    step = max(8, round(min(h, w)*.025))
    seeds = [(sx, sy)] + [(sx+dx*r*step, sy+dy*r*step)
                          for r in (1, 2, 3, 4) for dx, dy in
                          ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1))]
    for x, y in seeds:
        if not 4 <= x < w-4 or not 4 <= y < h-4:
            continue
        seed = np.median(lab[y-3:y+4,x-3:x+4].reshape(-1,3),axis=0)
        key = tuple(np.rint(seed/8).astype(int))
        if key in seen:
            continue
        seen.add(key)
        tolerance = float(np.clip(np.linalg.norm(seed[1:]-128)*.5,6,18))
        mask = ((np.linalg.norm(lab[:,:,1:]-seed[1:],axis=2)<tolerance)
                & (np.abs(lab[:,:,0]-seed[0])<100)).astype(np.uint8)
        mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((7,7),np.uint8))
        _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        label = labels[y,x]
        if not label or stats[label,cv2.CC_STAT_AREA] < 800:
            continue
        contours,_ = cv2.findContours(np.uint8(labels==label),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        contour = max(contours,key=cv2.contourArea)
        bx,by,bw,bh = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        if (min(bw,bh)<35 or bx<3 or by<3 or bx+bw>w-3 or by+bh>h-3
                or bw*bh>.65*w*h or area<.5*bw*bh):
            continue
        if cv2.pointPolygonTest(contour,(float(sx),float(sy)),False)>=0:
            candidates.append((area,contour))
    if not candidates:
        raise ValueError('CONTAINER_GEOMETRY: opening outline is clipped, too small or ambiguous')
    return max(candidates,key=lambda entry:entry[0])[1]



def _coverage(x,y,bx,by,bw,bh):
    return dict(top=int(np.sum(y<by+bh*.2)),bottom=int(np.sum(y>by+bh*.8)),
                left=int(np.sum(x<bx+bw*.2)),right=int(np.sum(x>bx+bw*.8)))


def _fit_plane(fit,normal):
    rng = np.random.default_rng(321)
    sample = fit[rng.choice(len(fit),min(len(fit),2500),replace=False)]
    best = np.zeros(len(sample),bool)
    for _ in range(180):
        tri = sample[rng.choice(len(sample),3,replace=False)]
        n = np.cross(tri[1]-tri[0],tri[2]-tri[0])
        length = np.linalg.norm(n)
        if length<1e-8: continue
        n /= length
        if n@normal<0: n=-n
        if n@normal<np.cos(np.radians(15)): continue
        hit = np.abs((sample-tri[0])@n)<.003
        if hit.sum()>best.sum(): best=hit
    if best.sum()<max(100,.6*len(sample)):
        return None
    origin = sample[best].mean(axis=0)
    _,_,axes = np.linalg.svd(sample[best]-origin,full_matrices=False)
    n = axes[-1]
    if n@normal<0:n=-n
    if n@normal<np.cos(np.radians(15)):
        return None
    error=np.abs((fit-origin)@n)*1000
    return origin,n,error,error<4



def _edge_masks(x,y,bx,by,bw,bh):
    u,v=(x-bx)/bw,(y-by)/bh
    sides=dict(top=(v<.2)&(u>=.2)&(u<=.8),bottom=(v>.8)&(u>=.2)&(u<=.8),
               left=(u<.2)&(v>=.2)&(v<=.8),right=(u>.8)&(v>=.2)&(v<=.8))
    return u,v,sides


def _has_four_distributed_edges(x,y,bx,by,bw,bh,minimum):
    u,v,sides=_edge_masks(x,y,bx,by,bw,bh)
    for name,mask in sides.items():
        if mask.sum()<minimum or np.ptp(u[mask]if name in ('top','bottom')else v[mask])<.25:
            return False
    return True

def _partial_flat_rim(fit,heights,x,y,table,normal,bx,by,bw,bh):
    # Exclude corner-only support: a strip along one edge must not count as
    # two other edges just because it reaches both ends of the image bbox.
    u,v,sides=_edge_masks(x,y,bx,by,bw,bh)
    minimum=max(12,int(len(fit)*.005))
    supported={name:mask for name,mask in sides.items() if mask.sum()>=minimum}
    if len(supported)<2:
        raise ValueError('CONTAINER_GEOMETRY: partial rim needs at least two separated supported edges')
    edge_heights={name:float(np.median(heights[mask]))for name,mask in supported.items()}
    edge_spans={name:float(np.ptp(u[mask] if name in ('top','bottom') else v[mask]))
                for name,mask in supported.items()}
    supported={name:mask for name,mask in supported.items() if edge_spans[name]>=.25}
    if len(supported)<2:
        raise ValueError('CONTAINER_GEOMETRY: partial rim samples are too localized across edges')
    centres=np.array([[np.mean(u[mask]),np.mean(v[mask])]for mask in supported.values()])
    separation=float(np.max(np.linalg.norm(centres[:,None]-centres[None,:],axis=2)))
    if separation<.35:
        raise ValueError('CONTAINER_GEOMETRY: partial rim edges are not sufficiently separated')
    median_heights=np.array([edge_heights[name]for name in supported])
    edge_spread = float(np.ptp(median_heights))
    # Rim samples can include the lower inner wall. With a modest spread
    # between medians, require substantial shared-height support on every edge.
    if edge_spread > 10.:
        raise ValueError('CONTAINER_GEOMETRY: partial rim edge heights disagree; flat-box model does not apply')
    flat_height=float(np.median(median_heights))
    error=np.abs(heights-flat_height)
    inliers=error<4.
    if inliers.sum()<120:
        raise ValueError('CONTAINER_GEOMETRY: insufficient consistent partial rim depth')
    # Verify the common-height inliers still support the same separated edges.
    common=[name for name,mask in supported.items() if (mask&inliers).sum()>=minimum
            and np.ptp(u[mask&inliers]if name in ('top','bottom')else v[mask&inliers])>=.25]
    if edge_spread > 6. and (
            len(common) != len(supported)
            or any(np.count_nonzero(mask & inliers) < .25 * np.count_nonzero(mask)
                   for mask in supported.values())):
        raise ValueError('CONTAINER_GEOMETRY: partial rim edge heights disagree; no shared rim band')
    if len(common)<2:
        raise ValueError('CONTAINER_GEOMETRY: fewer than two edges support a common rim height')
    origin=fit[inliers].mean(axis=0)
    origin+=normal*(flat_height/1000-(origin-table)@normal)
    diagnostics=dict(model='parallel_to_table',supported_edges=common,
        edge_median_heights_mm={name:edge_heights[name]for name in supported},
        edge_span_fraction={name:edge_spans[name]for name in supported},
        maximum_edge_separation_fraction=separation,estimated_height_mm=flat_height,
        edge_height_spread_mm=edge_spread)
    return origin,normal.copy(),error,inliers,diagnostics

def measure(observation, scene, handeye, position, *, depth):
    import cv2
    meta = observation['metadata']
    intr = meta['calibration']['rgb_intrinsics']
    if any(intr['coeffs']):
        raise ValueError('CONTAINER_GEOMETRY: rectified RGB intrinsics are required')
    image = cv2.imdecode(np.frombuffer(observation.get('jpeg', b''), np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != depth.shape:
        raise ValueError('CONTAINER_GEOMETRY: matching saved RGB and depth are required')
    h, w = depth.shape
    sx, sy = [min(round((v+1)*size/2), size-1) for v, size in zip(position, (w, h))]
    contour = opening_outline(image,(sx,sy))
    bx, by, bw, bh = cv2.boundingRect(contour)
    if min(bw,bh)<35 or bx<3 or by<3 or bx+bw>w-3 or by+bh>h-3 or bw*bh>.65*w*h:
        raise ValueError('CONTAINER_GEOMETRY: opening outline is clipped, too small or ambiguous')
    region = np.zeros((h,w),np.uint8)
    cv2.drawContours(region,[contour],-1,1,-1)
    area = int(region.sum())
    if area < .5*bw*bh:
        raise ValueError('CONTAINER_GEOMETRY: opening outline is too irregular')
    inside = cv2.distanceTransform(region,cv2.DIST_L2,5)
    band = float(np.clip(min(bw,bh)*.045,5,18))
    rim = (inside>1)&(inside<band)
    usable = rim&(depth>100)&(depth<2000)
    if usable.sum()<120 or usable.sum()<.2*rim.sum():
        raise ValueError('CONTAINER_GEOMETRY: insufficient valid rim depth')
    yy, xx = np.nonzero(usable)
    z = depth[yy,xx].astype(float)/1000
    camera = transform(np.asarray(meta['O_T_EE']).reshape(4,4,order='F'),'O_T_EE') @ transform(handeye['EE_T_camera'],'EE_T_camera')
    points = np.column_stack(((xx-intr['ppx'])*z/intr['fx'], (yy-intr['ppy'])*z/intr['fy'], z))
    points = points@camera[:3,:3].T+camera[:3,3]
    table = np.asarray(scene['table_point_base_mm'],dtype=float)/1000
    normal = np.asarray(scene['table_normal_base'],dtype=float)
    heights = (points-table)@normal*1000
    good = (heights>10)&(heights<350)
    if good.sum()<120:
        raise ValueError('CONTAINER_GEOMETRY: no raised rim above the table')
    hist, edges = np.histogram(heights[good],bins=np.arange(10,352,2))
    # Bottom/sidewall pixels can outnumber the thin lip in one frame. Select
    # the highest *supported* local cluster, never the most frequent height.
    # Isolated high outliers lack both histogram support and plane coverage.
    smooth = np.convolve(hist,np.ones(5),mode='same')
    peaks = [i for i,count in enumerate(hist)
             if count>=max(10,.02*good.sum()) and smooth[i]>=max(120,.12*good.sum())
             and count>=hist[max(0,i-1)] and count>=hist[min(len(hist)-1,i+1)]]
    if not peaks:
        raise ValueError('CONTAINER_GEOMETRY: no supported raised rim height cluster')
    index = max(peaks)
    peak = (edges[index]+edges[index+1])/2
    # Leave enough height span for a mildly sloped lip; the subsequent plane
    # fit and four-side coverage distinguish it from unrelated lower surfaces.
    selected = good&(np.abs(heights-peak)<max(10.,peak*.25))
    if selected.sum()<120:
        raise ValueError('CONTAINER_GEOMETRY: no supported rim height cluster')
    indices = np.flatnonzero(selected)
    fit = points[indices]
    # Retain the measured tilted plane when it is supported around all sides.
    plane = _fit_plane(fit,normal)
    method = 'rgb_connected_outline_depth_plane'
    if plane is not None:
        origin,n,error,inliers = plane
        coverage = _coverage(xx[indices][inliers],yy[indices][inliers],bx,by,bw,bh)
        minimum = max(12,int(inliers.sum()*.005))
    else:
        coverage = dict.fromkeys(('top','bottom','left','right'),0)
        minimum = 12
    partial = None
    if plane is None or not _has_four_distributed_edges(
            xx[indices][inliers],yy[indices][inliers],bx,by,bw,bh,minimum):
        # With incomplete rim depth, estimate only height: do not extrapolate
        # a poorly constrained tilt into the missing sides of a flat box.
        origin,n,error,inliers,partial = _partial_flat_rim(
            fit,heights[indices],xx[indices],yy[indices],table,normal,bx,by,bw,bh)
        coverage = _coverage(xx[indices][inliers],yy[indices][inliers],bx,by,bw,bh)
        method = 'rgb_outline_partial_rim_parallel_table'
    residual = float(np.quantile(error[inliers],.95))
    # Move well inside the outer silhouette to exclude the visible sidewall.
    opening = np.uint8(inside>2*band)
    opening_distance = cv2.distanceTransform(opening,cv2.DIST_L2,5)
    _, maximum, _, center = cv2.minMaxLoc(opening_distance)
    if maximum<8:
        raise ValueError('CONTAINER_GEOMETRY: no usable interior opening')
    cx, cy = center

    def intersect(pixels):
        pixels = np.asarray(pixels,dtype=float).reshape(-1,2)
        rays = np.column_stack(((pixels[:,0]-intr['ppx'])/intr['fx'],
                                (pixels[:,1]-intr['ppy'])/intr['fy'],np.ones(len(pixels))))@camera[:3,:3].T
        denominator = rays@n
        if np.any(denominator>=-1e-6):
            raise ValueError('CONTAINER_GEOMETRY: invalid opening-plane projection')
        scale = ((origin-camera[:3,3])@n)/denominator
        if np.any(scale<=0): raise ValueError('CONTAINER_GEOMETRY: opening is behind camera')
        return camera[:3,3]+rays*scale[:,None]

    target = intersect([[cx,cy]])[0]
    boundary = contour[:,0,:]
    projected = intersect(boundary)
    supported = heights[indices][inliers]
    # Use an upper bound across the outline AND supported measured points,
    # rather than the lower extrapolated center of a slightly sloping rim.
    height = max(float(np.max((projected-table)@normal)*1000),float(np.quantile(supported,.99)))
    if not 10<height<350:
        raise ValueError('CONTAINER_GEOMETRY: inferred rim height is outside supported range')
    opening_contours,_ = cv2.findContours(opening,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    opening_contour = max(opening_contours,key=cv2.contourArea)[:,0,:]
    edge = intersect(opening_contour)
    compact = cv2.approxPolyDP(opening_contour.astype(np.int32).reshape(-1,1,2),1.,True)[:,0,:]
    opening_boundary = intersect(compact)
    outer_boundary = intersect(cv2.approxPolyDP(contour, 1., True))
    tangent = edge-target
    tangent -= (tangent@normal)[:,None]*normal
    clearance = float(np.min(np.linalg.norm(tangent,axis=1))*1000)
    return dict(method=method, measured_rim_height_mm=height,
                rim_height_median_mm=float(np.median(supported)),
                rim_height_allowance_mm=max(5.,2*residual),
                rim_plane_point_base_mm=(origin*1000).tolist(), rim_plane_normal_base=n.tolist(),
                opening_point_base_mm=(target*1000).tolist(),opening_pixel=[int(cx),int(cy)],
                outer_boundary_base_mm=(outer_boundary*1000).tolist(),
                opening_boundary_base_mm=(opening_boundary*1000).tolist(),
                opening_boundary_px=compact.tolist(),
                opening_clearance_mm=clearance, bbox=[bx,by,bw,bh],
                valid_rim_fraction=float(usable.sum()/rim.sum()),supported_rim_points=int(inliers.sum()),
                coverage=coverage,plane_residual_p95_mm=residual,
                partial_rim=partial,
                observation_id=observation.get('result',{}).get('observation_id'))
