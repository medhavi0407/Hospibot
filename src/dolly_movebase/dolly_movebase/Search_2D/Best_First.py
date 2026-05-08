"""
Best-First Searching
@author: huiming zhou
"""

import os
import sys
import math
import heapq

sys.path.append(os.path.dirname(os.path.abspath(__file__)) + "/../")

from Search_2D import plotting, env
from Search_2D.Astar import AStar


class BestFirst(AStar):
    """BestFirst set the heuristics as the priority 
    """
    def searching(self):
        """
        Breadth-first Searching.
        :return: path, visited order
        """

        self.PARENT[self.s_start] = self.s_start
        self.g[self.s_start] = 0
        self.g[self.s_goal] = math.inf
        heapq.heappush(self.OPEN,
                       (self.heuristic(self.s_start), self.s_start))

        while self.OPEN:
            _, s = heapq.heappop(self.OPEN)
            self.CLOSED.append(s)

            if s == self.s_goal:
                break

            for s_n in self.get_neighbor(s):
                new_cost = self.g[s] + self.cost(s, s_n)

                if s_n not in self.g:
                    self.g[s_n] = math.inf

                if new_cost < self.g[s_n]:  # conditions for updating Cost
                    self.g[s_n] = new_cost
                    self.PARENT[s_n] = s

                    # best first set the heuristics as the priority 
                    heapq.heappush(self.OPEN, (self.heuristic(s_n), s_n))

        return self.extract_path(self.PARENT), self.CLOSED

    def convert_goal_to_path_in_map(self, path):

        '''BF = BestFirst(s_start, s_goal, 'euclidean')
        plot = plotting.Plotting(s_start, s_goal)
        path, visited = BF.searching()
        plot.animation(path, visited, "Best-first Searching")'''
        my_path = []
        last_slope = 0.0
        lth = len(path)
        if lth != 0 and lth >= 2:
            first = path[lth-1]
            if first[0]-path[lth-2][0] != 0:
                last_slope = (first[1]-path[lth-2][1]) / (first[0]-path[lth-2][0])
            else:
               last_slope = 5000.0

        print('path:--> {path}'.format_map(locals()))

        for g in range(lth-2,0,-1):
            if first[0]-path[g][0] != 0:
                slope = (first[1]-path[g][1]) / (first[0]-path[g][0])
            else:
                slope = 5000

            if slope != last_slope:
                print('first:-----------------------------> {first}'.format_map(locals()))
                first = path[g+1]
                my_path.append(first)
                if first[0]-path[g][0] != 0:
                    slope = (first[1]-path[g][1]) / (first[0]-path[g][0])
                else:
                    slope = 5000
                last_slope = slope
            if g == 1:
                first = path[0]
                my_path.append(first)
                break
        return my_path

def main():
    s_start = (2, 12)
    s_goal = (40, 39)


    BF = BestFirst(s_start, s_goal, 'euclidean')
    plot = plotting.Plotting(s_start, s_goal)

    path, visited = BF.searching()
    got = BF.convert_goal_to_path_in_map(path)
    print(got)

    plot.animation(path, visited, "Best-first Searching")  # animation'''


if __name__ == '__main__':
    main()


