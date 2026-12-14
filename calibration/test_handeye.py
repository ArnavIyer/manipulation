"""Independent geometry checks for robot/camera transform conventions."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from collect_handeye import flange_matrix
from solve_handeye import pack, unpack, project, solve, residual


class HandEyeChecks(unittest.TestCase):
    def test_matrix_matches_installed_sdk_position_and_orientation(self):
        from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics
        fk=C_PiperForwardKinematics(1)
        for q in [[9,12,-12,-9,25,70],[0,30,-40,15,-20,80]]:
            T=flange_matrix(q)
            sdk=np.array(fk.CalFK(np.radians(q).tolist())[-1])
            np.testing.assert_allclose(T[:3,3]*1000,sdk[:3],atol=1e-8)
            expected=Rotation.from_euler('xyz',sdk[3:],degrees=True).as_matrix()
            np.testing.assert_allclose(T[:3,:3],expected,atol=1e-8)

    def test_known_geometry_with_noisy_training_and_unseen_poses(self):
        rng=np.random.default_rng(42)
        X=unpack(np.array([.1,-.2,1.4,.03,-.045,.08]))
        Y=unpack(np.array([2.4,.1,-.2,.3,-.1,0.]))
        K=np.array([[615.,0,636],[0,615,406],[0,0,1]])
        D=np.array([-.03,.01,0,0,0,0,0,0])
        samples=[]
        for _ in range(24):
            C=unpack(np.r_[rng.normal([.15,0.,0.],.2),rng.normal([0.,0.,.5],[.05,.03,.03])])
            G=Y@np.linalg.inv(C)@np.linalg.inv(X)
            corners=project(C,K,D)+rng.normal(0,.06,(4,2))
            samples.append(dict(G=G,C=C,corners=corners))
        fit,_=solve(samples[:18],K,D)
        measured=unpack(fit.x[:6])
        self.assertLess(np.linalg.norm(measured[:3,3]-X[:3,3]),.001)
        self.assertLess(np.degrees(Rotation.from_matrix(measured[:3,:3].T@X[:3,:3]).magnitude()),.2)
        self.assertLess(np.sqrt(np.mean(residual(fit.x,samples[18:],K,D)**2)*2),.2)


if __name__=='__main__':unittest.main()
