import numpy as np

class ArmConfig:
    def __init__(self):
        self.min_encoder = np.array([1046, 1019, 1083,  991,  122, 1454])
        self.max_encoder = np.array([3094, 3067, 3131, 3039, 3982, 2616])

        self.min_theta = np.array([-np.pi/2, -np.pi/2, -np.pi/2, -np.pi, -1.500, -np.pi/15])
        self.max_theta = np.array([ np.pi/2,  np.pi/2,  np.pi/2,  0.000,  4.418,  np.pi/2])

        self.port = "/dev/ttyACM0"    
