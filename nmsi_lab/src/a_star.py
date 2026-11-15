#!/usr/bin/env python3

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from math import sqrt,floor

class AStarCalculator(Node):
    def __init__(self) -> None:
        super().__init__('a_star')

        self.fixed_frame = 'map'
        self.robot_frame = 'base_link'

        self.subscription = self.create_subscription(
            PoseStamped, '/goal_pose', self.pose_callback, 10)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.dilated_map_subscription = self.create_subscription(
            OccupancyGrid, '/map_dilated', self.dilated_map_callback, map_qos)
        self.cost_map_subscription = self.create_subscription(
            OccupancyGrid, '/map_cost', self.cost_map_callback, map_qos)

        self.publisher = self.create_publisher(Path, '/path', 10)
        self.map_dilated: OccupancyGrid | None = None
        self.map_cost: OccupancyGrid | None = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def pose_callback(self, pose: PoseStamped) -> None:

        try:
            trans = self.tf_buffer.lookup_transform(
                self.fixed_frame, self.robot_frame, Time())
        except TransformException as exc:
            self.get_logger().warning(
                f'Could not transform {self.robot_frame} to '
                f'{self.fixed_frame}: {exc}')
            return

        start = PoseStamped()
        start.header.frame_id = 'map'
        start.header.stamp = self.get_clock().now().to_msg()
        start.pose.position.x = trans.transform.translation.x
        start.pose.position.y = trans.transform.translation.y
        start.pose.position.z = trans.transform.translation.z
        start.pose.orientation = trans.transform.rotation

        self.update_map_info()
        self.get_logger().info("\nZadanie 1")
        self.a_star(start, pose, use_closed = False, use_neighbors_8 = False, use_costs = False, publish = False)
        self.get_logger().info("\nZadanie 2")
        self.a_star(start, pose, use_closed = False, use_neighbors_8 = True, use_costs = False, publish = False)
        self.get_logger().info("\nZadanie 3")
        self.a_star(start, pose, use_closed = False, use_neighbors_8 = True, use_costs = True, publish = False)
        #Zadanie 4 + użycie zmodyfikowanej funkcji kosztu.
        #Nowy koszt ma postać x^2 / 100 gdzie x to wartość kosztu z map_cost.
        #Daje to cost(100) = 100, ale coraz bardziej obniżone wartości kosztu dla niższych wartości x, np. cost(50) = 25, cost(90) = 81.
        #Powoduje to, że robot nadal unika dotykania ścian, ale jest mniej zachęcany do trzymania się na samym środku, co pozwala na znalezienie 
        #trochę krótszych ścieżek.
        #Korzystanie ze zmodyfikowanej fukncji kosztu można wyłączyć zmieniając use_modified_cost na False.
        self.get_logger().info("\nZadanie 4")
        self.a_star(start, pose, use_closed = True, use_neighbors_8 = True, use_costs = True, publish = True, use_modified_cost= False)

    def dilated_map_callback(self, map_msg: OccupancyGrid) -> None:
        self.map_dilated = map_msg

    def cost_map_callback(self, map_msg: OccupancyGrid) -> None:
        self.map_cost = map_msg

    def a_star(self, start: PoseStamped, end: PoseStamped, use_closed = True, use_neighbors_8 = True, 
               use_costs = True, publish = True, use_modified_cost  = False) -> None:
        start_node = (self.meter_to_index(start.pose.position.x,start.pose.position.y))
        goal_node = (self.meter_to_index(end.pose.position.x,end.pose.position.y))

        open = {}
        g = {}
        g[start_node] = 0
        open[start_node] = g[start_node] + self.heuristic(start_node,goal_node)  

        closed = {}
        parent = {} # aka przyszedłZ

        if(use_costs):
            k = 2
        else:
            k = 0

        visited_nodes = 0
        total_cost = 0

        calculated_path = Path()
        calculated_path.header.frame_id = 'map'
        calculated_path.header.stamp = self.get_clock().now().to_msg()

        while open:
            current_node = min(open, key=open.get)
            del open[current_node]
            visited_nodes += 1

            if(current_node == goal_node):
                total_cost = g[current_node]
                while True:
                    new_pose = self.pose_from_node(current_node)
                    calculated_path.poses.insert(0,new_pose)
                    if(current_node == start_node):
                        break
                    current_node = parent[current_node] 
                break

            if (use_closed):
                closed[current_node] = 1

            neighbors = self.get_neighbors(current_node,use_neighbors_8)  
            for neighbor_node in neighbors:
                if(neighbor_node in closed.keys() and use_closed):
                    continue
                
                #Kwadratowy wzrost kosztu daje niższy koszt dla większych odległości od przeszkód
                if(use_modified_cost):
                    modified_cost = (self.get_node_cost(neighbor_node)**2)/100
                else:
                    modified_cost = self.get_node_cost(neighbor_node)

                temp_g = g[current_node] + self.neighbor_cost(current_node,neighbor_node)*(1 + k*modified_cost/100) 
                if((not neighbor_node in g.keys()) or temp_g < g[neighbor_node]):
                    parent[neighbor_node] = current_node
                    g[neighbor_node] = temp_g
                    open[neighbor_node] = g[neighbor_node] + self.heuristic(neighbor_node,goal_node)
                    
        self.print_info(use_closed,use_neighbors_8,use_costs,use_modified_cost,visited_nodes,total_cost)

        if(publish):
            self.publisher.publish(calculated_path)
        
    def update_map_info(self) -> None:
        self.map_width = self.map_dilated.info.width
        self.map_height = self.map_dilated.info.height
        self.map_ox = self.map_dilated.info.origin.position.x
        self.map_oy = self.map_dilated.info.origin.position.y
        self.map_res = self.map_dilated.info.resolution
    
    def list_position(self,node: tuple) -> int:
        ix, iy = node
        return self.map_width*iy + ix

    def meter_to_index(self,x: float,y: float) -> tuple:
        ix = floor((x - self.map_ox)/self.map_res)
        iy = floor((y - self.map_oy)/self.map_res)
        #Jeżeli indeks wychodziłby poza mapę, co ustawiamy go na najbliższą możliwą wartość
        if(ix < 0):
            ix = 0
        elif(ix >= self.map_width):
            ix = self.map_width - 1

        if(iy < 0):
            iy = 0
        elif(iy >= self.map_height):
            iy = self.map_height - 1   

        return (ix, iy)

    def index_to_meter(self,node: tuple) -> float:
        ix, iy = node
        x = self.map_ox + (ix + 0.5)*self.map_res
        y = self.map_oy + (iy + 0.5)*self.map_res

        return x, y

    def get_node_cost(self,node: tuple) -> int:
        try:
            return self.map_cost.data[self.list_position(node)]
        except IndexError:
            return 100

    def is_node_reachable(self,node: tuple) -> bool:
        try:
            is_occupied = self.map_dilated.data[self.list_position(node)]
        except IndexError:
            return False

        if(is_occupied == 100):
            return False
        else:
            return True

    def get_neighbors(self,node: tuple,diagonals: bool) -> list:
        neighbors = []
        for i in range(-1,2):
            for j in range(-1,2):
                if(not diagonals and (i == j or (i == -1 and j == 1) or (i == 1 and j == -1))):
                    continue
                if(i == 0 and j == 0):
                    continue
                if(not self.is_node_reachable(node)):
                    continue
                neighbors.append((node[0] - i,node[1] - j))
        return neighbors

    def heuristic(self,node: tuple,end: tuple) -> float:
        x1,y1 = self.index_to_meter(node)
        x2,y2 = self.index_to_meter(end)
        return euclidean_distance(x1,y1,x2,y2)

    def pose_from_node(self,node: tuple) -> PoseStamped:
        new_pose = PoseStamped()
        new_pose.header.frame_id = 'map'
        new_pose.header.stamp = self.get_clock().now().to_msg()

        new_pose.pose.position.x, new_pose.pose.position.y = self.index_to_meter(node)
        new_pose.pose.position.z = 0.0
        new_pose.pose.orientation.x = 0.0
        new_pose.pose.orientation.y = 0.0
        new_pose.pose.orientation.z = 0.0
        new_pose.pose.orientation.w = 1.0

        return new_pose
    
    def print_info(self,use_closed: bool, use_neighbors_8: bool, use_costs: bool,use_modified_cost: bool , visited_nodes: int, total_cost: float) -> None:
        message = "Algorytm A* "

        if(use_neighbors_8):
            message += "z sąsiedztwem ośmiospójnym "
        else:
            message += "z sąsiedztwem czterospójnym "
        if(use_modified_cost):
            message += "z uwzględnieniem nieliniowej mapy kosztów "
        elif(use_costs):
            message += "z uwzględnieniem mapy kosztów "
        else:
            message += "bez uwzględnienia mapy kosztów "
        if(use_closed):
            message += "z listą przejrzanych"
        else:
            message += "bez listy przejrzanych"
        message += "."

        self.get_logger().info(message)
        self.get_logger().info(f"Łączny koszt ścieżki: {total_cost}.")
        self.get_logger().info(f"Liczba rozwiniętych wierzchołków: {visited_nodes}.")

    def neighbor_cost(self, start: tuple, neighbor: tuple) -> float:
        diff1, diff2 = abs(start[0]) - abs(neighbor[0]), abs(start[1]) - abs(neighbor[1])
        if(diff1 == 0 or diff2 == 0):
            return self.map_res
        else:
            return self.map_res*sqrt(2)

def euclidean_distance(x1: float,y1: float,x2: float,y2: float) -> float:
    return sqrt((x2-x1)**2+(y2-y1)**2)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarCalculator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
