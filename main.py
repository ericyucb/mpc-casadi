import numpy as np
import math
from simulator import Simulator, centerline
import matplotlib.pyplot as plt
from matplotlib import patches
import casadi as ca



sim = Simulator()
directions = []



def nearest_center_point(x, y):
        
    closest_point = None
    min_d = float('inf')
    for i, point in enumerate(CENTERLINE_POINTS):
        d = np.sqrt((x - point[0])**2 + (y - point[1])**2)
        if d < min_d:
            closest_point = i
            min_d = d

    return closest_point
    

def calculate_track_distance(step_size=0.01, tolerance=0.01):

    start_x, start_y = centerline(0.0)
    
    distance = 0
    while True:
        distance += step_size
        x, y = centerline(distance)
        
        if np.sqrt((x - start_x)**2 + (y - start_y)**2) < tolerance and distance > 2:
            return distance

def get_centerline_points():
    TRACK_DISTANCE = calculate_track_distance()
    DISTANCE_STEP = 0.5
    centerline_points = [centerline(i) for i in np.arange(0, TRACK_DISTANCE, DISTANCE_STEP)]
    return [point for point in centerline_points]

def plot_track_with_centerline(centerline_points):
    """Plot the track with centerline, cones, and car using scatter plots"""

    centerline_x = [point[0] for point in centerline_points]
    centerline_y = [point[1] for point in centerline_points]
    
    fig, ax = plt.subplots(1, 1, figsize=(12, 8))
    ax.set_aspect('equal')
    
    ax.scatter(*sim.left_cones.T, color='tab:blue', s=50, label='Left cones', alpha=0.7)
    ax.scatter(*sim.right_cones.T, color='tab:orange', s=50, label='Right cones', alpha=0.7)
    
    ax.scatter(centerline_x, centerline_y, color='green', s=20, label='Track centerline', alpha=0.8)
    
    ax.scatter(centerline_x[0], centerline_y[0], color='red', s=100, marker='o', label='Start', zorder=5)
    
    if len(centerline_x) > 1:
        ax.scatter(centerline_x[-1], centerline_y[-1], color='purple', s=100, marker='s', label='End', zorder=5)
    
    ax.set_xlabel('X Position (m)')
    ax.set_ylabel('Y Position (m)')
    ax.set_title('Track Layout with Centerline (Scatter Plot)')
    ax.legend()
    ax.grid(True, alpha=0.3)
    plt.show()
CENTERLINE_POINTS = get_centerline_points()


def car_kinematics_model(dt=0.05, length=1.58):
    #state variables
    x = ca.SX.sym('x')
    y = ca.SX.sym('y')
    heading = ca.SX.sym('heading')
    v = ca.SX.sym('v')
    steering_angle = ca.SX.sym('steering_angle')
    state = ca.vertcat(x, y, heading, v, steering_angle)
    
    #control variables
    a = ca.SX.sym('a')
    steering_rate = ca.SX.sym('steering_rate')
    controls = ca.vertcat(a, steering_rate)
    
    x_dot = v * ca.cos(heading)
    y_dot = v * ca.sin(heading)
    heading_dot = v * ca.tan(steering_angle) / length
    v_dot = a
    steering_angle_dot = steering_rate
    
    x_next = x + x_dot * dt
    y_next = y + y_dot * dt
    heading_next = heading + heading_dot * dt
    v_next = v + v_dot * dt
    steering_angle_next = steering_angle + steering_angle_dot * dt
    
    state_next = ca.vertcat(x_next, y_next, heading_next, v_next, steering_angle_next)
   
    f = ca.Function('car_kinematics_model', [state, controls], [state_next])
    return f

def optimizer():
    N=18
    f = car_kinematics_model()
    state_dim = 5
    control_dim = 2
    opti = ca.Opti()
    
    X = opti.variable(state_dim, N+1) #State
    U = opti.variable(control_dim, N) #Control
    
    x0 = opti.parameter(state_dim, 1)
    prev = opti.parameter(control_dim, 1) #Previous control input
    ref = opti.parameter(N+1, 2) #centerline reference
  
    
   #--------CONSTRAINT-------

    #State Contraints
    #bounds on steering angle
    opti.subject_to(X[4, :] >= -0.7)
    opti.subject_to(X[4, :] <= 0.7)
    

        
    for k in range(N):
        x_next = f(X[:, k], U[:, k])
        opti.subject_to(X[:, k+1] == x_next)
    #Control Contraints
    #bounds on acceleration
    opti.subject_to(U[0, :] >= -10)
    opti.subject_to(U[0, :] <= 4)
    # #bounds on steering rate
    opti.subject_to(U[1, :] >= -1)
    opti.subject_to(U[1, :] <= 1)
    
    # #initial state constraint
    opti.subject_to(X[:, 0] == x0)
   
        
    #---------------
    
    
    #----------COST FUNCTION-----------
    Q1 = ca.diag([1, 1])     # Much smaller control smoothness
    Q2 = ca.diag([10, 10])         # Smaller position tracking

    cost = 0

    for k in range(N):
        kth = U[:, k]
        km1 = U[:, k-1] if k>0 else prev
        diff = kth - km1
        cost += ca.mtimes([diff.T, Q1, diff])


    for k in range(N+1):
        if k < ref.shape[0]:
            pos_k = X[:2, k]
            ref_k = ref[k, :].T
            error_k = pos_k - ref_k
            
            cost += ca.mtimes([error_k.T, Q2, error_k])
    
   



#Final position error
    final_pos = X[:2, N]
    target = ref[-1]  
    distance = ca.mtimes([(final_pos - target).T, Q2, (final_pos - target)])
    cost += distance
    
    opti.minimize(cost)
    opti.solver('ipopt', {"ipopt.print_level": 0, "print_time": False})

    #----------------------
    
    
    return opti, X, U, prev, ref, x0
       

opti, X, U, prev, ref, x0 = optimizer()

previous_controls = ca.DM.zeros(2, 18)


def controller(x):
    """controller for a car

    Args:
        x (ndarray): numpy array of shape (5,) containing [x, y, heading, velocity, steering angle]

    Returns:
        ndarray: numpy array of shape (2,) containing [fwd acceleration, steering rate]
    """
    global previous_controls
    
    #------------------------Get the centerline point closest to the car-------------------
    reference = []
    
    x_c, y_c, heading, velocity, steering_angle = x
    
    N=18
    closest_point = nearest_center_point(x_c, y_c)

    # #Get the next N points away from the closest point    
    for i in range(N + 1):
        point = CENTERLINE_POINTS[(closest_point + i) % len(CENTERLINE_POINTS)]
        reference.append(point)
    
    #--------------------------------------------------------------    
    print("Here is the target: ", reference[-1])
    print("Here is the starting point: ", [x_c, y_c])
    print("Here is the reference line: ", reference)
    
    initial_X = ca.DM.zeros(5, N+1) #State
    initial_X[:, 0] = ca.DM(np.array(x))


    
    opti.set_initial(X, initial_X) #make sure the set the first state as initial state
    opti.set_initial(U, previous_controls) #take the previous output or 0 if it doesn't exist
    
    opti.set_value(prev, previous_controls[:, 0]) #set to previous control output if it exists, else 0
    opti.set_value(x0, ca.DM(np.array(x)))
    opti.set_value(ref, np.array(reference)) # this is the reference track

    try:
        opti.solve()
        
        previous_controls = opti.value(U)
    except:
        return opti.debug.value(U)[:, 0]
    print("OPTIMAL SOL ", opti.value(U)[:, 0])
    return opti.value(U)[:, 0]
    
    
   




# plot_track_with_centerline(CENTERLINE_POINTS)


    
sim.set_controller(controller)
sim.run(tf=20)
sim.animate()





