import math
import numpy as np
import matplotlib.pyplot as plt

def forward_kinematics_2dof(a1,a2,theta1deg,theta2deg):
    theta1rad=math.radians(theta1deg)
    theta2rad=math.radians(theta2deg)
    T01 = np.array([
        [math.cos(theta1rad),-math.sin(theta1rad),a1*math.cos(theta1rad)],
        [math.sin(theta1rad),math.cos(theta1rad),a1*math.sin(theta1rad)],
        [0,0,1]
    ])
    T12 = np.array([
        [math.cos(theta2rad),-math.sin(theta2rad),a2*math.cos(theta2rad)],
        [math.sin(theta2rad),math.cos(theta2rad),a2*math.sin(theta2rad)],
        [0,0,1]
    ])
    T02=np.dot(T01,T12)
    x=T02[0,2]
    y=T02[1,2]
    return x,y,T02 
def inverse_kinematics_2dof(a1,a2,targetx,targety):
    distsq=targetx**2 + targety**2
    dist=math.sqrt(distsq)
    if dist>(a1+a2) or dist<abs(a1-a2):
        print("Target is unreachable with given arm lengths value that you inputted")
        return None, None
    costheta2=(distsq-a1**2-a2**2)/(2*a1*a2)
    costheta2=max(min(costheta2,1),-1) 
    theta2radsol1=math.acos(costheta2) 
    theta2radsol2=-theta2radsol1      
    alpha=math.atan2(targety,targetx) 

    betanum1=a2*math.sin(theta2radsol1)
    betaden1=a1+a2*math.cos(theta2radsol1)
    beta1=math.atan2(betanum1,betaden1)
    theta1radsol1=alpha-beta1

    betanum2=a2*math.sin(theta2radsol2)
    betaden2=a1+a2*math.cos(theta2radsol2)
    beta2=math.atan2(betanum2,betaden2)
    theta1_rad_sol2=alpha-beta2

    theta1degsol1=math.degrees(theta1radsol1)
    theta2degsol1=math.degrees(theta2radsol1)
    theta1degsol2=math.degrees(theta1_rad_sol2)
    theta2degsol2=math.degrees(theta2radsol2)
    return (theta1degsol1,theta2degsol1),(theta1degsol2,theta2degsol2)
def plot_robot_arm(a1,a2, theta1, theta2, title="Arm Configuration", targetpoint=None):
    theta1rad=math.radians(theta1)
    theta2rad=math.radians(theta2)
    j1x=a1*math.cos(theta1rad)
    j1y=a1*math.sin(theta1rad)
    eex=a1*math.cos(theta1rad)+a2*math.cos(theta1rad+theta2rad)
    eey=a1*math.sin(theta1rad)+a2*math.sin(theta1rad+theta2rad)
    plt.figure(figsize=(8,8))
    plt.plot([0,j1x],[0,j1y],'b-o',linewidth=4,label='Femur(a1)') 
    plt.plot([j1x,eex],[j1y,eey],'r-o',linewidth=4,label='Tibia(a2)') 
    plt.plot(0,0,'ko',markersize=10,label='Base (Hip)') 
    plt.plot(eex,eey,'go',markersize=10,label='End-Effector (Foot)') 
    if targetpoint:
        plt.plot(targetpoint[0],targetpoint[1],'rx',markersize=12,label='Target (Inverse Kinematics Type)')
    maxreach=a1+a2
    plt.xlim(-(maxreach+1),maxreach+1)
    plt.ylim(-(maxreach+1),maxreach+1)
    plt.axhline(0,color='gray',linestyle='--',linewidth=0.5)
    plt.axvline(0,color='gray',linestyle='--',linewidth=0.5)
    plt.grid(True)
    plt.xlabel('X-axis')
    plt.ylabel('Y-axis')
    plt.title(title)
    plt.legend()
    plt.gca().set_aspect('equal', adjustable='box')
    plt.show()
if __name__ == "__main__":
    print("Forward & Inverse Kinematics (Robot Arm with 2 DoF) :D")
    try:
        femur=float(input("Input length of Femur(a1) that you desired: "))
        tibia=float(input("Input length of Tibia(a2) that you desired: "))
    except ValueError:
        print("Invalid input, please enter numeric values for either femur or tibia :).")
        exit()
    while True:
        print("\nChoose these option below:")
        print("1. Forward Kinematics")
        print("2. Inverse Kinematics")
        print("3. Exit")
        choice = input("Enter your choice of either 1, 2, or 3: ")
        if choice == '1':
            try:
                theta1_deg=float(input("Input angle of Hip Joint (theta1): "))
                theta2_deg=float(input("Input angle of Knee Joint (theta2): "))
            except ValueError:
                print("Invalid input, Please enter numeric values for angle value :>.")
                continue
            x_fk, y_fk, T_fk = forward_kinematics_2dof(femur,tibia,theta1_deg,theta2_deg)
            print("\nResult of Forward Kinematics")
            print(f"Femur (A1) = {femur}")
            print(f"Tibia (A2) = {tibia}")
            print(f"Hip angle (theta1) = {theta1_deg}°")
            print(f"Knee angle (theta2) = {theta2_deg}°")
            print("\nEnd-Effector Position (Foot):")
            print(f"X = {x_fk:.4f}")
            print(f"Y = {y_fk:.4f}")
            print("\nHomogeneous Transformation Matrix (T02):")
            print(T_fk)
            plot_robot_arm(femur,tibia,theta1_deg,theta2_deg,"Forward Kinematics Result")
        elif choice == '2':
            try:
                target_x=float(input("Enter X coordinate: "))
                target_y=float(input("Enter Y coordinate: "))
            except ValueError:
                print("Invalid input. Please enter numeric values for target coordinates.")
                continue
            solutions=inverse_kinematics_2dof(femur,tibia,target_x,target_y)
            if solutions:
                (theta1_sol1,theta2_sol1),(theta1_sol2,theta2_sol2)=solutions
                print("\nResult of Inverse Kinematics")
                print(f"X = {target_x}, Y = {target_y}")
                print("\nFirst Solution (Elbow/Knee Up):")
                print(f"Hip Angle (theta1) = {theta1_sol1:.4f}°")
                print(f"Knee Angle (theta2) = {theta2_sol1:.4f}°")
                plot_robot_arm(femur,tibia,theta1_sol1,theta2_sol1,"Inverse Kinematics First Solution ",(target_x,target_y))
                print("\nSecond Solution (Elbow/Knee Down):")
                print(f"Hip Angle (theta1)={theta1_sol2:.4f}°")
                print(f"Knee Angle (theta2)={theta2_sol2:.4f}°")
                plot_robot_arm(femur,tibia,theta1_sol2,theta2_sol2,"Inverse Kinematics Second Solution",(target_x,target_y))
            else:
                print("Inverse Kinematics failed to find a solution :V (Broken).")
        elif choice == '3':
            print("Exiting program, buh bye boi!")
            break
        else:
            print("Invalid choice, please enter either 1, 2, or 3 blyat.")