"""Duo 의 움직임만 아이작심 PhysX 로 바꾼 환경. 화면과 카메라 렌더링은 쓰지 않는다.
바퀴 두 개를 돌려 마찰로 굴러가는 터틀봇 4 두 대와, 판마다 조금씩 다른 벽과 물건을 세운다.
카메라에 무엇이 보이는지는 가벼운 시뮬과 똑같이 거리, 각도, 가려짐으로 계산한다.
SimulationApp 을 먼저 띄운 뒤에 불러와야 한다."""
import math, numpy as np, torch
import omni.usd, omni.physx
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, Gf, Sdf
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation
from sim import *

RW, SEP, MASS = .03575, .233, 3.9      # Create 3 바퀴 반지름, 바퀴 간격, TB4 무게(공식 약 3.9 kg)
PDT = 1 / 120.                         # 물리 한 칸
GAP = 7.                               # 판 사이 간격 m


def box(st, path, x0, y0, x1, y1, h, mat):
    c = UsdGeom.Cube.Define(st, path); c.CreateSizeAttr(1.)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, h / 2)); x.AddScaleOp().Set(Gf.Vec3f(float(x1 - x0), float(y1 - y0), h))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim()); bind(c, mat)


def bind(p, mat):
    UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(mat, materialPurpose='physics')


def material(st, path, mu):
    m = UsdShade.Material.Define(st, path); a = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    a.CreateStaticFrictionAttr(mu); a.CreateDynamicFrictionAttr(mu); a.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim()).CreateFrictionCombineModeAttr('min'); return m


def robot(st, path, rub, ice):
    """몸통(반지름 0.17 m 원기둥) + 바퀴 2 + 미끄러지는 받침 2"""
    root = UsdGeom.Xform.Define(st, path); UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    px = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); px.CreateEnabledSelfCollisionsAttr(False); px.CreateSolverPositionIterationCountAttr(8); px.CreateSolverVelocityIterationCountAttr(1)
    b = UsdGeom.Xform.Define(st, path + '/base'); UsdPhysics.RigidBodyAPI.Apply(b.GetPrim())
    m = UsdPhysics.MassAPI.Apply(b.GetPrim()); m.CreateMassAttr(MASS - .4); m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, .08)); m.CreateDiagonalInertiaAttr(Gf.Vec3f(.045, .045, .05))
    c = UsdGeom.Cylinder.Define(st, path + '/base/body'); c.CreateRadiusAttr(ROBOT_R); c.CreateHeightAttr(.33); c.CreateAxisAttr('Z')
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0, 0, .18)); UsdPhysics.CollisionAPI.Apply(c.GetPrim()); bind(c, ice)
    for k, x in (('front', .12), ('rear', -.12)):
        s = UsdGeom.Sphere.Define(st, f'{path}/base/{k}'); s.CreateRadiusAttr(.01)
        UsdGeom.Xformable(s).AddTranslateOp().Set(Gf.Vec3d(x, 0, .0105)); UsdPhysics.CollisionAPI.Apply(s.GetPrim()); bind(s, ice)
    for k, y in (('left', SEP / 2), ('right', -SEP / 2)):
        w = UsdGeom.Xform.Define(st, f'{path}/{k}'); UsdGeom.Xformable(w).AddTranslateOp().Set(Gf.Vec3d(0, y, RW)); UsdPhysics.RigidBodyAPI.Apply(w.GetPrim())
        m = UsdPhysics.MassAPI.Apply(w.GetPrim()); m.CreateMassAttr(.2); m.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1.3e-4, 1e-4))
        s = UsdGeom.Sphere.Define(st, f'{path}/{k}/tire'); s.CreateRadiusAttr(RW); UsdPhysics.CollisionAPI.Apply(s.GetPrim()); bind(s, rub)
        j = UsdPhysics.RevoluteJoint.Define(st, f'{path}/{k}_joint'); j.CreateAxisAttr('Y')
        j.CreateBody0Rel().SetTargets([path + '/base']); j.CreateBody1Rel().SetTargets([f'{path}/{k}'])
        j.CreateLocalPos0Attr(Gf.Vec3f(0, y, RW)); j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot0Attr(Gf.Quatf(1)); j.CreateLocalRot1Attr(Gf.Quatf(1))
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), 'angular'); d.CreateTypeAttr('force'); d.CreateStiffnessAttr(0.); d.CreateDampingAttr(.01); d.CreateMaxForceAttr(1.5)


class IsaacDuo(Duo):
    def __init__(s, n, maps, seed=0, **k):
        s.ready = False
        s.world = World(physics_dt=PDT, rendering_dt=PDT, stage_units_in_meters=1., backend='torch', device='cuda:0')
        st = omni.usd.get_context().get_stage()
        px = PhysxSchema.PhysxSceneAPI.Apply(st.GetPrimAtPath(s.world.get_physics_context().prim_path))
        for a, v in dict(GpuFoundLostPairsCapacity=2 ** 19, GpuFoundLostAggregatePairsCapacity=2 ** 19, GpuTotalAggregatePairsCapacity=2 ** 18, GpuMaxRigidContactCount=2 ** 19, GpuMaxRigidPatchCount=2 ** 17, GpuHeapCapacity=2 ** 25, GpuTempBufferCapacity=2 ** 23).items():
            getattr(px, f'Create{a}Attr')(v)
        rub, ice, mid = material(st, '/World/rub', .9), material(st, '/World/ice', .02), material(st, '/World/floorm', 1.)
        side = int(math.ceil(math.sqrt(n))); s.off = np.array([[(i % side) * GAP, (i // side) * GAP] for i in range(n)], np.float32)
        L = side * GAP + 5
        box(st, '/World/ground', -5, -5, L, L, .1, mid); UsdGeom.Xformable(st.GetPrimAtPath('/World/ground')).GetOrderedXformOps()[0].Set(Gf.Vec3d((L - 5) / 2, (L - 5) / 2, -.05))
        M = len(maps['need'])
        for i in range(n):
            e = f'/World/envs/e{i}'; X = UsdGeom.Xform.Define(st, e); X.AddTranslateOp().Set(Gf.Vec3d(float(s.off[i, 0]), float(s.off[i, 1]), 0))
            for j, b in enumerate(maps['boxes'][i % M]): box(st, f'{e}/w{j}', *map(float, b), .4, ice)
            for j, (x, y, z) in enumerate(maps['objs'][i % M]): box(st, f'{e}/o{j}', float(x - z / 2), float(y - z / 2), float(x + z / 2), float(y + z / 2), .3, ice)
            for r in range(2):
                robot(st, f'{e}/r{r}', rub, ice); UsdGeom.Xformable(st.GetPrimAtPath(f'{e}/r{r}')).AddTranslateOp().Set(Gf.Vec3d(4.6, 1.3 + r, .002))
        s.rob = Articulation('/World/envs/e*/r[0-1]', name='robots', reset_xform_properties=False); s.world.scene.add(s.rob); s.world.reset()
        # 이름 순서(e0, e1, e10 ...)가 번호 순서와 달라서 자리를 맞춘다
        P = [p.split('/') for p in s.rob.prim_paths]; s.slot = torch.tensor([int(p[3][1:]) * 2 + int(p[4][1:]) for p in P], device='cuda')
        s.inv = torch.argsort(s.slot); s.offt = torch.as_tensor(s.off, device='cuda').repeat_interleave(2, 0)
        s.wl = [s.rob.dof_names.index(q) for q in ('left_joint', 'right_joint')]
        ob = maps['objs']; ob = np.concatenate([ob[..., :2] - ob[..., 2:] / 2, ob[..., :2] + ob[..., 2:] / 2], -1)
        s.solid = torch.as_tensor(np.concatenate([maps['boxes'], ob], 1), device='cuda')
        s.sub = round(DT / PDT); s.fixed = torch.arange(n, device='cuda') % M
        super().__init__(n, maps, seed=seed, **k)
        s.ready = True; s.place(s.e)

    def place(s, i):
        """판 i 의 로봇을 s.x 자리에 세운다"""
        g = (i[:, None] * 2 + torch.arange(2, device=s.dev)).flatten(); x = s.x[i].reshape(-1, 3)
        p = torch.cat([x[:, :2] + s.offt[g], torch.full((len(g), 1), .002, device=s.dev)], -1)
        q = torch.stack([torch.cos(x[:, 2] / 2), 0 * x[:, 2], 0 * x[:, 2], torch.sin(x[:, 2] / 2)], -1)
        id = s.inv[g]
        s.rob.set_world_poses(p, q, indices=id); s.rob.set_velocities(torch.zeros(len(g), 6, device=s.dev), indices=id)
        s.rob.set_joint_velocities(torch.zeros(len(g), 2, device=s.dev), indices=id); s.rob.set_joint_velocity_targets(torch.zeros(len(g), 2, device=s.dev), indices=id)

    def reset(s, m):
        super().reset(m)
        if s.ready and m.any(): s.place(m.nonzero()[:, 0])

    def pose(s):
        p, q = s.rob.get_world_poses(clone=False); p, q = p[s.inv] - torch.cat([s.offt, 0 * s.offt[:, :1]], -1), q[s.inv]
        yaw = torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
        return torch.cat([p[:, :2], yaw[:, None]], -1).view(s.n, 2, 3), p[:, 2]

    def move(s, c0):
        """s.v, s.w 는 바퀴가 따라갈 속도(실측 지연, 가속 포함). 실제로 얼마나 갔는지는 PhysX 가 정한다."""
        v, w = s.v * s.sg, s.w * s.tg
        t = torch.zeros(2 * s.n, 2, device=s.dev)
        t[:, s.wl[0]], t[:, s.wl[1]] = ((v - w * SEP / 2) / RW).flatten(), ((v + w * SEP / 2) / RW).flatten()
        s.rob.set_joint_velocity_targets(t[s.slot])
        for _ in range(s.sub): s.world.step(render=False)
        s.x, s.z = s.pose()
        # 닿음: 가벼운 시뮬의 격자(2.5 cm)는 거칠어서 벽 상자와의 실제 거리로 잰다
        c, u = s.x[..., None, :2], s.solid[s.mid][:, None]
        d = torch.maximum(torch.maximum(u[..., :2] - c, c - u[..., 2:]), torch.zeros((), device=s.dev)).norm(dim=-1).amin(-1)
        gap = (s.x[:, 0, :2] - s.x[:, 1, :2]).norm(dim=-1) - 2 * ROBOT_R
        return ((d < ROBOT_R + .003) & (s.v > .02)) | ((gap < .003)[:, None] & (s.v > .02))

