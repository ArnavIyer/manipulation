"""Fit camera/flange and tag/base transforms, reserving whole poses for validation."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from estimate_geometry import tag_poses

WRIST='CV2L7610005W'
CONTEXT='CV2L7610012F'
OBJ=np.array([[-.04,.04,0],[.04,.04,0],[.04,-.04,0],[-.04,-.04,0]],dtype=float)


def pack(T):
    return np.r_[Rotation.from_matrix(T[:3,:3]).as_rotvec(),T[:3,3]]


def unpack(x):
    T=np.eye(4)
    T[:3,:3]=Rotation.from_rotvec(x[:3]).as_matrix()
    T[:3,3]=x[3:6]
    return T


def average(transforms):
    T=np.eye(4)
    T[:3,:3]=Rotation.from_matrix(np.array([t[:3,:3] for t in transforms])).mean().as_matrix()
    T[:3,3]=np.mean([t[:3,3] for t in transforms],axis=0)
    return T


def camera_params(meta):
    i,d=meta['intrinsic'],meta['distortion']
    return np.array([[i['fx'],0,i['cx']],[0,i['fy'],i['cy']],[0,0,1.]]),np.array([d[k] for k in ['k1','k2','p1','p2','k3','k4','k5','k6']])


def project(T,K,D):
    return cv2.projectPoints(OBJ,cv2.Rodrigues(T[:3,:3])[0],T[:3,3],K,D)[0].reshape(4,2)


def load(directory):
    metas={m['serial']:m for m in json.loads((directory/'cameras.json').read_text())}
    samples=[]
    rejected=[]
    for path in sorted(directory.glob('pose_*/sample.json')):
        s=json.loads(path.read_text())
        good=[]
        for c in s['cameras']:
            if c['serial']!=WRIST:continue
            for observation in c['observations']:
                for tag in observation['tags']:
                    if tag['id']!=0 or tag['allowed_correction_bits']!=0:continue
                    corners=np.array(tag['corners_px'])
                    if tag['min_edge_px']<25 or corners.min()<15 or corners[:,0].max()>1265 or corners[:,1].max()>785:continue
                    if not tag['pose_candidates'] or tag['pose_candidates'][0]['reprojection_rms_px']>1:continue
                    good.append(corners)
        if len(good)<4:
            rejected.append(dict(path=str(path),reason='Fewer than four high-quality tag-0 observations'))
            continue
        corners=np.mean(good,axis=0)
        spread=float(np.max(np.std(good,axis=0)))
        if spread>.6:
            rejected.append(dict(path=str(path),reason='Corner instability',max_corner_std_px=spread))
            continue
        candidates=tag_poses(corners,metas[WRIST]['intrinsic'],metas[WRIST]['distortion'],.08)
        samples.append(dict(name=path.parent.name,label=s['label'],G=np.array(s['T_base_flange']),
                            corners=corners,C=np.array(candidates[0]['T_camera_tag']),candidates=candidates,
                            corner_std_px=spread,source=s))
    return metas,samples,rejected


def residual(x,samples,K,D):
    X,Y=unpack(x[:6]),unpack(x[6:])
    out=[]
    for s in samples:
        C=np.linalg.inv(X)@np.linalg.inv(s['G'])@Y
        out.extend((project(C,K,D)-s['corners']).ravel())
        # Avoid solutions placing a target behind the imager.
        if C[2,3]<=0:out[-8:]=np.array(out[-8:])+10000
    return np.array(out)


def solve(samples,K,D):
    seeds=[]
    for name in ['PARK','TSAI','HORAUD','ANDREFF','DANIILIDIS']:
        try:
            R,t=cv2.calibrateHandEye([s['G'][:3,:3] for s in samples],[s['G'][:3,3] for s in samples],
                                    [s['C'][:3,:3] for s in samples],[s['C'][:3,3] for s in samples],
                                    method=getattr(cv2,'CALIB_HAND_EYE_'+name))
            X=np.eye(4);X[:3,:3]=R;X[:3,3]=t.ravel()
            if not np.isfinite(X).all() or np.linalg.norm(X[:3,3])>1:continue
            Y=average([s['G']@X@s['C'] for s in samples])
            fit=least_squares(residual,np.r_[pack(X),pack(Y)],args=(samples,K,D),loss='soft_l1',f_scale=.5,
                              x_scale='jac',max_nfev=350,ftol=1e-11,xtol=1e-11,gtol=1e-10)
            rms=float(np.sqrt(np.mean(residual(fit.x,samples,K,D)**2)*2))
            seeds.append((rms,name,fit))
        except (cv2.error,ValueError,np.linalg.LinAlgError):continue
    if not seeds:raise ValueError('No finite hand-eye initializer; need more varied poses')
    seeds.sort(key=lambda x:x[0])
    return seeds[0][2],dict(initializers=[dict(method=n,corner_rms_px=r) for r,n,_ in seeds])


def evaluate(samples,X,Y,K,D):
    result=[]
    for s in samples:
        prediction=np.linalg.inv(X)@np.linalg.inv(s['G'])@Y
        # Choose planar candidate with best consistency against independently fitted geometry.
        candidates=[np.array(c['T_camera_tag']) for c in s['candidates']]
        C=min(candidates,key=lambda C:np.linalg.norm((s['G']@X@C)[:3,3]-Y[:3,3])+ .1*Rotation.from_matrix(Y[:3,:3].T@(s['G']@X@C)[:3,:3]).magnitude())
        implied=s['G']@X@C
        error=project(prediction,K,D)-s['corners']
        result.append(dict(pose=s['name'],label=s['label'],pixel_rms=float(np.sqrt(np.mean(np.sum(error**2,axis=1)))),
                           tag_base_translation_error_mm=float(np.linalg.norm(implied[:3,3]-Y[:3,3])*1000),
                           tag_base_rotation_error_deg=float(np.degrees(Rotation.from_matrix(Y[:3,:3].T@implied[:3,:3]).magnitude())),
                           max_corner_std_px=s['corner_std_px']))
    summary={}
    for key in ['pixel_rms','tag_base_translation_error_mm','tag_base_rotation_error_deg']:
        a=np.array([r[key] for r in result])
        summary[key]=dict(median=float(np.median(a)),rms=float(np.sqrt(np.mean(a*a))),max=float(a.max())) if len(a) else None
    return dict(summary=summary,poses=result,primary_metric="pixel_rms",
                pose_error_note="Translation and rotation errors select the planar PnP branch using fitted geometry; these errors are branch-conditioned.")


def quality_tag_corners(sample,serial,metas,tag_id):
    """Apply the primary-tag quality gates to one camera's repeated observations."""
    good=[]
    meta=metas[serial]
    for c in sample['source']['cameras']:
        if c['serial']!=serial:continue
        for observation in c['observations']:
            for tag in observation['tags']:
                if tag['id']!=tag_id or tag['allowed_correction_bits']!=0:continue
                corners=np.array(tag['corners_px'])
                if (tag['min_edge_px']<25 or corners.min()<15 or
                    corners[:,0].max()>meta['width']-15 or corners[:,1].max()>meta['height']-15):continue
                candidates=tag_poses(corners,meta['intrinsic'],meta['distortion'],.08)
                if not candidates or candidates[0]['reprojection_rms_px']>1:continue
                good.append(corners)
    if len(good)<4 or np.max(np.std(good,axis=0))>.6:return None
    mean=np.mean(good,axis=0)
    candidates=tag_poses(mean,meta['intrinsic'],meta['distortion'],.08)
    if not candidates or candidates[0]['reprojection_rms_px']>1:return None
    return mean,np.array(candidates[0]['T_camera_tag'])


def other_tag_check(train,test,X,context_hypotheses,metas,tag_id=43):
    """Fit tag43 from training wrist views; score context branches without fitting context pixels."""
    K,D=camera_params(metas[WRIST])
    records=[]
    heldout=[]
    context=[]
    for samples,is_train in [(train,True),(test,False)]:
        for s in samples:
            wrist=quality_tag_corners(s,WRIST,metas,tag_id)
            if wrist is not None:
                mean,C=wrist
                (records if is_train else heldout).append((s['G'],mean,C,s['name']))
            ctx=quality_tag_corners(s,CONTEXT,metas,tag_id)
            # Branch selection uses training context observations only; heldouts stay independent.
            if ctx is not None:context.append((ctx[0],s['name'],is_train))
    result=dict(tag_id=tag_id,wrist_pose_count=len(records),wrist_source_poses=[r[3] for r in records],
                selected_context_branch_index=0,branch_selection_status='unresolved_default_best_tag0_reprojection',
                context_branch_scores=[],
                note='Tag43 base pose uses training wrist views only. Training context tag43 pixels select the context branch, so their error is a branch-selection diagnostic. Heldout tag43 predictions exclude heldout pixels from fitting and selection. Shared intrinsics, tag sizes, robot kinematics and tag0 hand-eye errors remain systematic limitations.')
    # X is already fixed: two distinct square views overdetermine the six
    # unknowns in Y43. This is a limited cross-camera check, not another
    # hand-eye calibration or independent metrology.
    if len(records)<2:
        result['status']='insufficient_other_tag_wrist_views'
        return result
    initial=average([g@X@c for g,px,c,n in records])
    def fun(x):
        Y=unpack(x)
        return np.concatenate([(project(np.linalg.inv(X)@np.linalg.inv(g)@Y,K,D)-px).ravel() for g,px,c,n in records])
    fit=least_squares(fun,pack(initial),loss='soft_l1',f_scale=.5,x_scale='jac',max_nfev=250)
    Y=unpack(fit.x)
    ck,cd=camera_params(metas[CONTEXT])
    def rms(errors):return float(np.sqrt(np.mean(errors))) if len(errors) else None
    scores=[]
    for i,base_context in enumerate(context_hypotheses):
        C=np.linalg.inv(base_context)@Y
        positive=bool(((C[:3,:3]@OBJ.T)+C[:3,3,None])[2].min()>0)
        predicted=project(C,ck,cd)
        errors=[np.sum((predicted-px)**2,axis=1) for px,n,is_train in context if is_train]
        unseen=[np.sum((predicted-px)**2,axis=1) for px,n,is_train in context if not is_train]
        scores.append(dict(branch_index=i,positive_depth=positive,training_context_prediction_corner_rms_px=rms(errors),
                           heldout_context_prediction_corner_rms_px=rms(unseen)))
    eligible=[r for r in scores if r['positive_depth'] and r['training_context_prediction_corner_rms_px'] is not None]
    if fit.success and eligible:
        result['selected_context_branch_index']=min(eligible,key=lambda r:r['training_context_prediction_corner_rms_px'])['branch_index']
        result['branch_selection_status']='selected_by_training_tag43_cross_camera_agreement_requires_physical_review'
    selected=result['selected_context_branch_index']
    result.update(status='other_tag_cross_camera_metrics_reported',T_base_other_tag=Y.tolist(),
                  view_support='two_view_cross_camera_consistency_only' if len(records)==2 else 'multiple_view_cross_camera_consistency',
                  fit_success=bool(fit.success),fit_message=str(fit.message),context_branch_scores=scores,
                  wrist_fit_corner_rms_px=float(np.sqrt(np.mean(fun(fit.x)**2)*2)),
                  context_observation_pose_count=len(context),
                  context_training_pose_count=sum(is_train for px,n,is_train in context),
                  context_heldout_pose_count=sum(not is_train for px,n,is_train in context),
                  context_prediction_corner_rms_px=scores[selected]['training_context_prediction_corner_rms_px'],
                  heldout_wrist_pose_count=len(heldout),
                  heldout_wrist_predictions=[dict(pose=n,pixel_rms=float(np.sqrt(np.mean(np.sum((project(np.linalg.inv(X)@np.linalg.inv(g)@Y,K,D)-px)**2,axis=1))))) for g,px,c,n in heldout])
    return result


def bootstrap(samples,fit,K,D,count):
    rng=np.random.default_rng(20261113)
    values=[]
    for _ in range(count):
        subset=[samples[i] for i in rng.integers(len(samples),size=len(samples))]
        b=least_squares(residual,fit.x,args=(subset,K,D),loss='soft_l1',f_scale=.5,x_scale='jac',max_nfev=100)
        if b.success and np.isfinite(b.x).all():values.append(b.x)
    if len(values)<5:return dict(successful_resamples=len(values),status='too_few')
    a=np.array(values)
    X=unpack(fit.x[:6])
    angular=np.array([np.degrees(Rotation.from_matrix(X[:3,:3].T@unpack(v[:6])[:3,:3]).magnitude()) for v in a])
    return dict(successful_resamples=len(values),requested_resamples=count,
                wrist_mount_translation_std_mm=(np.std(a[:,3:6],axis=0,ddof=1)*1000).tolist(),
                wrist_mount_rotation_deviation_deg_p95=float(np.percentile(angular,95)),
                base_tag_translation_std_mm=(np.std(a[:,9:12],axis=0,ddof=1)*1000).tolist(),
                note='Whole-pose bootstrap estimates sensitivity to this dataset; excludes tag-size, intrinsics, kinematic-model, and mounting systematics.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--holdout',nargs='*',default=[])
    p.add_argument('--bootstrap',type=int,default=0)
    args=p.parse_args()
    metas,samples,rejected=load(args.directory)
    train=[s for s in samples if s['name'] not in args.holdout]
    test=[s for s in samples if s['name'] in args.holdout]
    if len(train)<5:raise ValueError('Need at least five varied training poses')
    K,D=camera_params(metas[WRIST])
    fit,methods=solve(train,K,D)
    X,Y=unpack(fit.x[:6]),unpack(fit.x[6:])
    singular=np.linalg.svd(fit.jac,compute_uv=False)
    # Translation columns use metres; report that scale dependence explicitly.
    rotation_vectors=[]
    for i,a in enumerate(train):
        for b in train[i+1:]:rotation_vectors.append(Rotation.from_matrix(a['G'][:3,:3].T@b['G'][:3,:3]).as_rotvec())
    axis_singular=np.linalg.svd(rotation_vectors,compute_uv=False)
    context_corners=[]
    for s in train:
        valid=quality_tag_corners(s,CONTEXT,metas,0)
        if valid is not None:context_corners.append(valid[0])
    if not context_corners:raise ValueError('No quality-approved context tag0 views')
    ck,cd=camera_params(metas[CONTEXT])
    cc=np.mean(context_corners,axis=0)
    cp=tag_poses(cc,metas[CONTEXT]['intrinsic'],metas[CONTEXT]['distortion'],.08)
    context_T_tag=np.array(cp[0]['T_camera_tag'])
    context_hypotheses=[Y@np.linalg.inv(np.array(c['T_camera_tag'])) for c in cp]
    other_check=other_tag_check(train,test,X,context_hypotheses,metas)
    selected_branch=other_check['selected_context_branch_index']
    base_context=context_hypotheses[selected_branch]
    context_holdout=[]
    for s in test:
        for c in s['source']['cameras']:
            if c['serial']!=CONTEXT:continue
            for o in c['observations']:
                for tag in o['tags']:
                    if tag['id']==0:context_holdout.append(np.sum((project(np.linalg.inv(base_context)@Y,ck,cd)-tag['corners_px'])**2,axis=1))
    result=dict(status='fit_computed_validation_metrics_reported' if len(test)>=4 else 'provisional_insufficient_holdout',
                validation_passed=None,validation_note='Metrics reported without automatic acceptance; review heldout pixel errors, excitation and systematic limitations.',
                optimizer_success=bool(fit.success),optimizer_message=str(fit.message),
                convention='T_A_B maps B into A; translation metres; camera x right y down z forward; flange is SDK modified-DH link6, dh_is_offset=1',
                tag_family='36h11',tag_id=0,tag_black_square_m=.08,tag_size_source='user measurement',
                T_flange_wrist_camera=X.tolist(),T_base_tag0=Y.tolist(),T_base_context_camera=base_context.tolist(),
                wrist_mount_translation_mm=(X[:3,3]*1000).tolist(),wrist_mount_euler_xyz_deg=Rotation.from_matrix(X[:3,:3]).as_euler('xyz',degrees=True).tolist(),
                training_pose_count=len(train),heldout_pose_count=len(test),rejected_samples=rejected,
                training=evaluate(train,X,Y,K,D),heldout=evaluate(test,X,Y,K,D),
                context_training_tag0_reprojection_rms_px=cp[selected_branch]['reprojection_rms_px'],
                context_heldout_tag0_pixel_rms=float(np.sqrt(np.mean(context_holdout))) if context_holdout else None,
                context_tag0_metric_note='Context heldout tag0 reprojection measures camera/tag stability only: base and hand-eye transforms cancel algebraically.',
                selected_context_branch_index=selected_branch,
                context_transform_hypotheses=[dict(branch_index=i,T_base_context_camera=T.tolist()) for i,T in enumerate(context_hypotheses)],
                planar_context_candidates=cp,
                conditioning=dict(jacobian_singular_values=singular.tolist(),jacobian_condition_number=float(singular[0]/singular[-1]),
                                  jacobian_units='rotation radians, translation metres; parameter scaling affects condition number',
                                  relative_rotation_axis_singular_values=axis_singular.tolist(),
                                  max_pair_rotation_deg=float(np.degrees(max(np.linalg.norm(v) for v in rotation_vectors)))),
                solver=methods,cameras=metas,
                limitations=['Residuals test internal geometric consistency, not independent metrology or robot absolute accuracy.',
                             'Factory intrinsics retained; table tag flatness and size errors can cause systematic bias.',
                             'Context camera planar PnP ambiguity retained; physical branch validation is required.',
                             'No camera-to-robot latency or gripper-tip transform is calibrated.'])
    result['other_tag_cross_camera_validation']=other_check
    if args.bootstrap:result['bootstrap_uncertainty']=bootstrap(train,fit,K,D,args.bootstrap)
    args.out.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:result[k] for k in ['status','training_pose_count','heldout_pose_count','wrist_mount_translation_mm','wrist_mount_euler_xyz_deg','conditioning']},indent=2))
    print('Training',result['training']['summary']);print('Heldout',result['heldout']['summary'])


if __name__=='__main__':main()
