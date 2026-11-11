"""Rebuild the IP570 resistive-angle 20 ms public regression model."""
import math

import numpy as np
from scipy.linalg import expm, solve_discrete_are
from scipy.signal import cont2discrete, place_poles


def build():
    # Both vendor parameter.m variants agree here. They differ in LQR Q[0,0].
    p = dict(m=0.0923, M=0.1945, l=0.195, J=0.0029, g=9.8,
             R=3.75, r=0.018, Km=0.183, Ke=0.232, I=7.083e-6)
    m, M, l, J, g, resistance, r, km, ke, inertia = p.values()
    moving, rod = M + inertia/r**2, J + m*l**2
    qeq = m*J + rod*moving
    ac = np.array([[0, 1, 0, 0], [0, -km*ke*rod/(2*qeq*resistance*r**2), -m*m*l*l*g/qeq, 0],
                   [0, 0, 0, 1], [0, m*l*km*ke/(2*qeq*resistance*r**2), m*g*l*(moving+m)/qeq, 0]])
    bc = km/(2*qeq*resistance*r)*np.array([[0], [rod], [0], [-m*l]])
    cp = np.eye(4)[[0,2]]
    aug = np.zeros((5,5))
    aug[:4,:4], aug[:4,4:] = ac, bc
    discrete = expm(aug*.020)
    ap, bp = discrete[:4,:4], discrete[:4,4:]
    ap_ref, bp_ref, _, _, _ = cont2discrete((ac,bc,cp,np.zeros((2,1))),.020)
    np.testing.assert_allclose(ap,ap_ref,atol=1e-13,rtol=0)
    np.testing.assert_allclose(bp,bp_ref,atol=1e-13,rtol=0)
    assert np.linalg.matrix_rank(np.column_stack([np.linalg.matrix_power(ap,n)@bp for n in range(4)]))==4
    assert np.linalg.matrix_rank(np.vstack([cp@np.linalg.matrix_power(ap,n) for n in range(4)]))==4

    def feedback(position_weight):
        q = np.diag([position_weight,0,2000,0])
        p = solve_discrete_are(ap,bp,q,[[1.]])
        k = np.linalg.solve(np.eye(1)+bp.T@p@bp,bp.T@p@ap)
        residual = np.linalg.norm(ap.T@p@ap-p-ap.T@p@bp@k+q,np.inf)
        assert residual < 1e-6
        return k, float(residual)

    k, residual = feedback(6000)
    # Independently compare with the constants in the vendor LQR C example.
    np.testing.assert_allclose(k[0],[-64.3246,-51.7069,-109.4812,-19.5620],rtol=0,atol=5e-5)
    k_gmr, _ = feedback(12000)
    poles = np.exp(-.020*np.array([12,14,16,18]))
    l_gain = place_poles(ap.T,cp.T,poles).gain_matrix.T
    np.testing.assert_allclose(np.sort(np.linalg.eigvals(ap-l_gain@cp)),np.sort(poles),atol=1e-8,rtol=0)
    a,b,c,d = ap-bp@k-l_gain@cp,l_gain,-k,np.zeros((1,2))
    signed = np.block([[a,b],[c,d]])
    quantized = np.floor(signed*65536+.5).astype(np.int64)
    assert np.max(abs(quantized)) < 1<<23
    aq,bq,cq,dq = quantized[:4,:4]/65536,quantized[:4,4:]/65536,quantized[4:,:4]/65536,quantized[4:,4:]/65536
    delay_radii = {}
    for ms in (0,4,8,9,12,16,20):
        bnew = expm(aug*((20-ms)/1000))[:4,4:]
        transition = np.block([[ap+bnew@dq@cp,bnew@cq,bp-bnew],
                               [bq@cp,aq,np.zeros((4,1))],
                               [dq@cp,cq,np.zeros((1,1))]])
        delay_radii[str(ms)] = float(max(abs(np.linalg.eigvals(transition))))
        assert delay_radii[str(ms)] < 1
    matrices = dict(Ac=ac,Bc=bc,Ap=ap,Bp=bp,Cp=cp,A=a,B=b,C=c,D=d,K=k,L=l_gain)
    return dict(period_us=20000, input_unit='V', output_unit='V',
        state=['position_m','velocity_m_s','upright_angle_rad','angular_velocity_rad_s'],
        measurement=['position_m','upright_angle_rad'],vendor_parameters=p,
        lqr_q_diagonal=[6000,0,2000,0], lqr_r=1, observer_decay_per_second=[12,14,16,18],
        matrices={n:v.tolist() for n,v in matrices.items()}, matrix_q16=quantized.tolist(),
        vendor_gmr_variant_k=k_gmr.tolist(),riccati_residual=residual,
        feedback_radius=float(max(abs(np.linalg.eigvals(ap-bp@k)))),
        observer_radius=float(max(abs(np.linalg.eigvals(ap-l_gain@cp)))),
        quantized_nominal_fixed_delay_radii=delay_radii)


def public_input(model):
    # Feed the voltage model's nominal capture trajectory to the public replay.
    # The 24 stored measurements repeat; the firmware's estimator does not reset.
    mat = {name:np.array(value) for name,value in model['matrices'].items()}
    ap,bp,cp,a,b,c,d = (mat[name] for name in ('Ap','Bp','Cp','A','B','C','D'))
    x = np.array([0.,0.,math.radians(1),0.])
    estimate = x.copy()
    initial = np.floor(estimate*65536+.5).astype(int).tolist()
    measurements = []
    for _ in range(24):
        y = cp @ x
        measurements.append(np.floor(y*65536+.5).astype(int).tolist())
        voltage = c@estimate+d@y
        estimate = a@estimate+b@y
        x = ap@x+bp@voltage
    return initial, measurements
