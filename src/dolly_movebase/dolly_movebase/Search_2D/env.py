"""
Env 2D
@author: huiming zhou
"""


class Env:
    def __init__(self):
        self.x_range = 41  # size of background
        self.y_range = 41
        self.motions = [(-1, 0), (-1, 1), (0, 1), (1, 1),
                        (1, 0), (1, -1), (0, -1), (-1, -1)]
        self.obs = self.obs_map()

    def update_obs(self, obs):
        self.obs = obs

    def obs_map(self):
        """
        Initialize obstacles' positions
        :return: map of obstacles
        """

        x = self.x_range
        y = self.y_range
        obs = set()

        a = 19; b = 21
        x1 = 9; x2 = 11
        y1 = 29; y2 = 31

        for i in range(a, b):
            obs.add((i, x1))
        for i in range(a, b):
            obs.add((i, x2))

        for i in range(a, b):
            obs.add((i, y1))
        for i in range(a, b):
            obs.add((i, y2))            

        for i in range(a, b):
            obs.add((x1, i))
        for i in range(a, b):
            obs.add((x2, i))

        for i in range(a, b):
            obs.add((y1, i))
        for i in range(a, b):
            obs.add((y2, i))            



        return obs
