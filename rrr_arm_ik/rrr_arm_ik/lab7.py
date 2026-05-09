import numpy as np
import modern_robotics as mr

# Define Link Lengths
L1, L2, L3 = 0.5, 0.4, 0.3
L_total = L1 + L2 + L3

# M matrix: Z-axis points forward along the arm
M = np.array([
    [ 0, 0, 1, L1 + L2 + L3],
    [ 0, 1, 0, 0],
    [-1, 0, 0, 0],
    [ 0, 0, 0, 1]
])

# Space-Frame Screws: Joint 2 & 3 now rotate about -Y 
# so a positive angle moves the arm UP (+Z)
Slist = np.array([
    [0,  0, 1, 0, 0, 0],   # S1 (Yaw about +Z)
    [0, -1, 0, 0, 0, 0],   # S2 (Pitch about -Y at origin)
    [0, -1, 0, 0, 0, -L1]  # S3 (Pitch about -Y at x=L1)
]).T

# Body-Frame Screws: Accurately mapped to the new M and -Y axes
Blist = np.array([
    [-1,  0, 0,          0, L1+L2+L3, 0],  # B1
    [ 0, -1, 0, -(L1+L2+L3),        0, 0],  # B2
    [ 0, -1, 0,   -(L2+L3),        0, 0]   # B3
]).T
# ---------------------------------------------------------


def IK_analytical(T_desired, elbow_up=True):
    # Extract the wrist position by moving back along the Z-axis of the end-effector
    px = T_desired[0, 3] - L3 * T_desired[0, 2] 
    py = T_desired[1, 3] - L3 * T_desired[1, 2]
    pz = T_desired[2, 3] - L3 * T_desired[2, 2]
    
    # Calculate joint 1 (Base rotation)
    theta1 = np.arctan2(py, px)
    
    # Calculate radius in the XY plane and height Z
    r = np.sqrt(px**2 + py**2)
    s = pz
    
    # Law of Cosines for the arm triangle
    D = (r**2 + s**2 - L1**2 - L2**2) / (2 * L1 * L2)
    
    if abs(D) > 1:
        raise ValueError('Target out of reach')
        
    # Choose elbow configuration
    sign1 = 1 if elbow_up else -1
    
    # Calculate joints 2 and 3
    theta3 = np.arctan2(sign1 * np.sqrt(1 - D**2), D)
    theta2 = np.arctan2(s, r) - np.arctan2(L2 * np.sin(theta3), L1 + L2 * np.cos(theta3))
    
    return np.array([theta1, theta2, theta3])

def IK_numerical(T_desired, theta0, eomg=1e-3, ev=1e-3, max_iter=50):
    theta = np.array(theta0, dtype=float)
    i, success = 0, False
    
    while i < max_iter:
        # Calculate current pose
        T_cur = mr.FKinSpace(M, Slist, theta)
        
        # Calculate body twist error
        Vb = mr.se3ToVec(mr.MatrixLog6(mr.TransInv(T_cur) @ T_desired))
        
        # Calculate Body Jacobian
        Jb = mr.JacobianBody(Blist, theta)
        
        # Check error magnitudes
        err_omg = np.linalg.norm(Vb[:3])
        err_v = np.linalg.norm(Vb[3:])
        
        # If error is within tolerances, we succeeded
        if err_omg < eomg and err_v < ev:
            success = True
            break
            
        # Update step using the pseudoinverse
        theta += np.linalg.pinv(Jb) @ Vb
        i += 1
        
    print(f'Converged: {success} in {i} iterations')
    return theta, success



if __name__ == "__main__":
    # Exercise 4.3 - Comparison Study
    results = []
    print("Running Comparison Study on 10 Random Configurations...\n")

    for i in range(10):
        # Generate random joint angles within limits (-pi/2 to pi/2)
        theta_true = np.random.uniform(-np.pi/2, np.pi/2, 3)
        
        # Calculate the target transformation matrix (Forward Kinematics)
        T_target = mr.FKinSpace(M, Slist, theta_true)
        
        # 1. Analytical IK
        try:
            th_a = IK_analytical(T_target)
            # Calculate error: max absolute difference between FK of solution and T_target
            err_a = np.max(np.abs(mr.FKinSpace(M, Slist, th_a) - T_target))
        except Exception as e:
            err_a = float('inf')
            
        # 2. Numerical IK (Using a zero vector as the initial guess)
        th_n, ok = IK_numerical(T_target, np.zeros(3))
        if ok:
            err_n = np.max(np.abs(mr.FKinSpace(M, Slist, th_n) - T_target))
        else:
            err_n = float('inf')
            
        results.append((err_a, err_n))

    # Print Results
    print('\n--- Error Results ---')
    print('Analytical errors:', [f"{r[0]:.2e}" for r in results])
    print('Numerical errors: ', [f"{r[1]:.2e}" for r in results])