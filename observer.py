from ulab import numpy as np

class Observer:

    def __init__(self):
        self.Ao = np.array([
            [0.71653131057378927, -13.876839847401829, 
             0.017008121365572646],
            [0.017008121365572639, 0.013560052283631552, 
             0.00017951271806564129],
            [0, -272.88353362527914, 1],
        ])

        self.Bo = np.array([
            [0.8248938862302736, 13.876839847401829],
            [0.008706366826183606, 0.98643994771636845],
            [0, 272.88353362527914],
        ])
        
        self.Co = np.array([
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1],
        ])

        self.Do = np.array([
            [0, 0],
            [0, 0],
            [0, 0],
        ])

        self.x_h = np.array([
            [0.0],
            [0.0],
            [0.0],
        ])

        self.w = np.array([
            [0.0],
            [0.0],
        ])

   
    def reset(self, position):
        
        self.x_h[0,0] = 0
        self.x_h[1,0] = position
        self.x_h[2,0] = 0

        self.w[0,0] = 0
        self.w[1,0] = position
    
    def output(self):
        return np.dot(self.Co, self.x_h) + np.dot(self.Do, self.w)

    def update(self, voltage, position): 
        self.w[0,0] = voltage
        self.w[1,0] = position
        x_next = np.dot(self.Ao, self.x_h) + np.dot(self.Bo, self.w)
        self.x_h = x_next