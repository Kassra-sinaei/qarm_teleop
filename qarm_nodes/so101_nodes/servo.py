
# from FTServo_Python.sms_sts.ping import PortHandler, sms_sts
from scservo_sdk import * 
import numpy as np
import time


class FTServo:
    """
    Basic class for operasting SO-101 Arm in position contorl mode

    """

    def __init__(self, baudrate=1000000, config=None, follower=True):
        # Load Arm Data
        self.min_encoder = config.min_encoder
        self.max_encoder = config.max_encoder
        self.min_theta = config.min_theta
        self.max_theta = config.max_theta
        self.id = [1, 2, 3, 4, 5, 6]

        # Connect to Arm
        self.portHandler = PortHandler(config.port)
        self.packetHandler = sms_sts(self.portHandler)
        self.is_open = True

        try:
            self.portHandler.openPort()
            self.portHandler.setBaudRate(baudrate)
        except Exception as e:
            print(f"Error opening port: {e}")
            raise e
        
        if follower:
            pass
        else:
            pass
        

        self.raw_positions = np.zeros(6)
        self.raw_velocity = np.zeros(6)
        self.theta = np.zeros(6)
        self._prev_theta = None
        self._prev_time = None
        pass
    
    def arm_disable(self):
        # Disable torques for all motors (!arm will fall)
        if not self.is_open: pass
        for i in self.id:
            self.packetHandler.write1ByteTxRx(i, 40, 0)
        pass

    def arm_enable(self):
        # Enable torques for all motors
        if not self.is_open: return
        for i in self.id:
            self.packetHandler.write1ByteTxRx(i, 40, 1)

    def close(self):
        if not self.is_open: return
        # Disable Torque - fix: write1ByteTxRx takes 3 args (id, address, value)
        for i in self.id:
            self.packetHandler.write1ByteTxRx(i, 40, 0)
        time.sleep(0.1)
        self.portHandler.closePort()
        self.is_open = False
    
    def __del__(self):
        """
        Destructor: Attempts to cleanup if the user forgot to call close().
        """
        self.close()
    
    def get_pose(self):
        """
        Reads encoder values from the arm servos and converts them to angular positions in radians

        Returns
            self.theta: array-like of shape (6,)
                Current angular positions in radians for each of the 6 servos
        """

        # Read positions from each servo
        for idx, scs_id in enumerate(self.id):
            self.raw_positions[idx], _, _ = self.packetHandler.ReadPos(scs_id)

        # Convert to angles
        self.theta = (self.raw_positions - self.min_encoder) * (self.max_theta - self.min_theta) / (self.max_encoder - self.min_encoder) + self.min_theta

        # Estimate velocity by finite difference (rad/s)
        now = time.time()
        if (self._prev_time is None) or (self._prev_theta is None):
            # first sample — cannot estimate velocity yet
            self.raw_velocity = np.zeros_like(self.theta)
        else:
            dt = now - self._prev_time
            if dt <= 0:
                self.raw_velocity = np.zeros_like(self.theta)
            else:
                self.raw_velocity = (self.theta - self._prev_theta) / dt

        # save for next call
        self._prev_time = now
        self._prev_theta = self.theta.copy()

        return self.theta, self.raw_velocity
    
    def send_pose(self, target):
        """
        Sends new servo angular position targets to the arm servo bus

        target: array-like of shape (6,)
            Target angular positions in radians for each of the 6 servos
        """
        inc = (target - self.min_theta) * (self.max_encoder - self.min_encoder) / (self.max_theta - self.min_theta) + self.min_encoder
        self.packetHandler.WritePosEx(1, int(inc[0]), 1500, 254)
        self.packetHandler.WritePosEx(2, int(inc[1]), 1500, 254)
        self.packetHandler.WritePosEx(3, int(inc[2]), 1500, 254)
        self.packetHandler.WritePosEx(4, int(inc[3]), 1500, 254)
        self.packetHandler.WritePosEx(5, int(inc[4]), 1500, 254)
        self.packetHandler.WritePosEx(6, int(inc[5]), 1500, 254)
        pass

if __name__ == "__main__":
    from follower import ArmConfig as FollowerConfig
    follower_config = FollowerConfig()
    follower_arm = FTServo(config=follower_config, follower=True)
    import time
    try:
        while True:
            theta, _ = follower_arm.get_pose()
            print(theta * 180 / np.pi)
            
            follower_arm.arm_enable()
            follower_arm.send_pose(np.array([0, 0, 0, 0, 0, 0]))
            time.sleep(5)
            follower_arm.arm_disable()
            time.sleep(5)

    except KeyboardInterrupt:
        print("\nCtrl+C detected. Exiting...")
    
    finally:
        follower_arm.close()