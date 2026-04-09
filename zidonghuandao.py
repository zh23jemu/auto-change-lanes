import random
import time
import cvxpy as cp

# 车辆之间的最小距离限制
D0 = 50.0  # 车辆之间的最小距离限制为50米

# 车辆长度
VEHICLE_LENGTH = 5.0  # 车辆长度为5米

# 最小安全换道距离
MIN_LANE_CHANGE_DISTANCE = 70.0 + VEHICLE_LENGTH  # 最小安全换道距离为70米加上车长

# 全局变量：存储被移除的车辆
# 格式：[vehicle_id]
removed_vehicles = []

# 专用车道车速限制
MIN_SPEED = 27.78  # 最低车速：27.78 m/s (100 km/h)
MAX_SPEED = 33.33  # 最高车速：33.33 m/s (120 km/h)

# 混合车道车速限制
MIN_SPEED_MIXED = 22.22  # 最低车速：22.22 m/s (80 km/h)
MAX_SPEED_MIXED = MAX_SPEED  # 最高车速：与专用车道相同

# 速度比限制
SPEED_RATIO_LIMIT = 1.01  # 速度比限制：101%

# 换道控制目标参数
TARGET_LANE_CHANGE_GAP = 55.0  # 理想前后车间距
MIN_CONTROL_SAFE_GAP = 45.0    # 控制阶段最小安全间距
MAX_ACCELERATION = 2.0
MIN_ACCELERATION = -3.0

# ===================== 状态管理类 =====================
class VehicleStateManager:
    """
    车辆状态管理类，线程安全地管理所有车辆状态
    避免全局变量滥用和状态不一致问题
    """
    def __init__(self):
        self.vehicle_positions = {}
        self.vehicle_speeds = {}
        self.vehicle_accelerations = {}
        self.vehicle_lanes = {}
        self.communication_states = {}
        self.mixed_lane_groups = {}
    
    def get_position(self, vehicle_id, default=150.0):
        """获取车辆位置"""
        return self.vehicle_positions.get(vehicle_id, default)
    
    def set_position(self, vehicle_id, position):
        """设置车辆位置"""
        self.vehicle_positions[vehicle_id] = position
    
    def get_speed(self, vehicle_id, default=25.0):
        """获取车辆速度"""
        return self.vehicle_speeds.get(vehicle_id, default)
    
    def set_speed(self, vehicle_id, speed):
        """设置车辆速度"""
        self.vehicle_speeds[vehicle_id] = speed
    
    def get_acceleration(self, vehicle_id, default=0.0):
        """获取车辆加速度"""
        return self.vehicle_accelerations.get(vehicle_id, default)
    
    def set_acceleration(self, vehicle_id, acceleration):
        """设置车辆加速度"""
        self.vehicle_accelerations[vehicle_id] = acceleration
    
    def get_lane(self, vehicle_id, default='mixed'):
        """获取车辆车道"""
        return self.vehicle_lanes.get(vehicle_id, default)
    
    def set_lane(self, vehicle_id, lane):
        """设置车辆车道"""
        self.vehicle_lanes[vehicle_id] = lane
    
    def get_communication_state(self, vehicle_id, default=False):
        """获取通信状态"""
        return self.communication_states.get(vehicle_id, default)
    
    def set_communication_state(self, vehicle_id, state):
        """设置通信状态"""
        self.communication_states[vehicle_id] = state
    
    def get_mixed_lane_groups(self):
        """获取混合车道群组"""
        return self.mixed_lane_groups
    
    def set_mixed_lane_group(self, group_id, vehicles):
        """设置混合车道群组"""
        self.mixed_lane_groups[group_id] = vehicles
    
    def ensure_vehicle_exists(self, vehicle_id, default_speed=25.0, default_position=150.0, default_acceleration=0.0):
        """确保车辆存在于所有状态字典中"""
        if vehicle_id not in self.vehicle_speeds:
            self.vehicle_speeds[vehicle_id] = default_speed
            print(f"[INIT] 车辆 {vehicle_id} 速度初始化为 {default_speed:.2f} m/s")
        if vehicle_id not in self.vehicle_positions:
            self.vehicle_positions[vehicle_id] = default_position
            print(f"[INIT] 车辆 {vehicle_id} 位置初始化为 {default_position:.2f} m")
        if vehicle_id not in self.vehicle_accelerations:
            self.vehicle_accelerations[vehicle_id] = default_acceleration
            print(f"[INIT] 车辆 {vehicle_id} 加速度初始化为 {default_acceleration:.2f} m/s^2")
        if vehicle_id not in self.vehicle_lanes:
            self.vehicle_lanes[vehicle_id] = 'mixed'
            print(f"[INIT] 车辆 {vehicle_id} 车道初始化为混合车道")

# 全局状态管理器实例
state_manager = VehicleStateManager()

# 兼容旧代码的全局变量引用（逐步替换）
vehicle_positions = state_manager.vehicle_positions
vehicle_speeds = state_manager.vehicle_speeds
vehicle_accelerations = state_manager.vehicle_accelerations
vehicle_lanes = state_manager.vehicle_lanes
communication_states = state_manager.communication_states
mixed_lane_groups = state_manager.mixed_lane_groups

# ===================== 基础函数 =====================
def update_vehicle_position(vehicle_id, time_elapsed):
    """
    更新车辆实时位置（单个车辆）
    :param vehicle_id: 车辆ID
    :param time_elapsed: 时间间隔（秒）
    """
    if vehicle_id in vehicle_positions and vehicle_id in vehicle_speeds:
        # 根据速度更新位置
        # 注意：根据用户定义的坐标系，下游=0，上游=更大的值
        # 车辆由下游驶向上游，位置值随时间增加
        vehicle_positions[vehicle_id] += vehicle_speeds[vehicle_id] * time_elapsed
        print(f"[UPDATE] 车辆 {vehicle_id} 位置已更新：{vehicle_positions[vehicle_id]:.2f} m")


def update_multiple_vehicles_positions(vehicle_ids, time_elapsed):
    """
    同时更新多个车辆的位置（时间同步更新）
    :param vehicle_ids: 车辆ID列表
    :param time_elapsed: 时间间隔（秒）
    """
    # 首先收集所有车辆的当前状态（确保基于同一时间点的状态更新）
    updates = []
    for vehicle_id in vehicle_ids:
        if vehicle_id in vehicle_positions and vehicle_id in vehicle_speeds:
            current_position = vehicle_positions[vehicle_id]
            current_speed = vehicle_speeds[vehicle_id]
            new_position = current_position + current_speed * time_elapsed
            updates.append((vehicle_id, new_position))
    
    # 然后统一更新所有车辆的位置
    for vehicle_id, new_position in updates:
        vehicle_positions[vehicle_id] = new_position
        print(f"[SYNC_UPDATE] 车辆 {vehicle_id} 位置已同步更新：{new_position:.2f} m")


def set_vehicle_communication(vehicle_id, status):
    """
    设置车辆通信状态
    :param vehicle_id: 车辆ID
    :param status: 通信状态（True/False）
    """
    communication_states[vehicle_id] = status


def ensure_vehicle_in_dicts(vehicle_id, default_speed=25.0, default_position=150.0, default_acceleration=0.0):
    """
    确保车辆存在于所有必要的字典中
    :param vehicle_id: 车辆ID
    :param default_speed: 默认速度
    :param default_position: 默认位置
    :param default_acceleration: 默认加速度
    """
    state_manager.ensure_vehicle_exists(vehicle_id, default_speed, default_position, default_acceleration)


def calculate_group_length(group_vehicles):
    """
    统一计算群组长度
    根据坐标系定义：首车在上游（位置值大），尾车在下游（位置值小）
    群组长度 = 首车位置 - 尾车位置 + 车长
    :param group_vehicles: 群组车辆ID列表
    :return: 群组长度（米）
    """
    if not group_vehicles or len(group_vehicles) == 0:
        return 0.0
    
    if len(group_vehicles) == 1:
        return VEHICLE_LENGTH
    
    # 按位置排序群组车辆（位置大的在前，因为上游位置值大）
    sorted_group = sorted(group_vehicles, key=lambda x: vehicle_positions.get(x, 0), reverse=True)
    
    first_vehicle = sorted_group[0]  # 上游车辆（位置大）
    last_vehicle = sorted_group[-1]  # 下游车辆（位置小）
    
    if first_vehicle in vehicle_positions and last_vehicle in vehicle_positions:
        first_position = vehicle_positions[first_vehicle]
        last_position = vehicle_positions[last_vehicle]
        # 正确计算：首车在上游（位置值大），尾车在下游（位置值小）
        length = first_position - last_position + VEHICLE_LENGTH
        # 检查计算结果是否为负值（位置关系错误）
        if length < 0:
            print(f"[ERROR] 群组长度计算错误：首车位置({first_position:.2f}m) < 尾车位置({last_position:.2f}m)")
            return abs(length)  # 仅用于错误恢复
        return length
    else:
        # 使用默认估算
        return len(group_vehicles) * VEHICLE_LENGTH


def is_vehicle_available(vehicle_id, requesting_vehicle_id=None):
    """
    检查车辆是否可用（未处于通信状态且满足最小距离限制要求）
    :param vehicle_id: 车辆ID
    :param requesting_vehicle_id: 请求通信的车辆ID（可选）
    :return: 是否可用
    """
    # 实时更新所有相关车辆的位置
    all_vehicles = list(vehicle_positions.keys())
    update_multiple_vehicles_positions(all_vehicles, 0.1)  # 同步更新0.1秒
    
    # 检查通信状态
    if vehicle_id in communication_states and communication_states[vehicle_id]:
        return False
    
    # 检查安全距离
    if vehicle_id in vehicle_positions:
        current_position = vehicle_positions[vehicle_id]
        
        # 找到实际的前车（位置值大于当前车辆的车）
        front_vehicles = []
        for vid in vehicle_positions:
            if vid != vehicle_id and vehicle_positions[vid] > current_position:
                front_vehicles.append((vehicle_positions[vid], vid))
        
        # 找到最近的前车
        if front_vehicles:
            # 按位置值排序，找到最近的前车（位置值最小的前车）
            front_vehicles.sort(reverse=True)  # 位置值大的在前
            nearest_front_position, nearest_front_id = front_vehicles[-1]  # 最近的前车
            
            # 计算距离：前车位置 - 当前车辆位置
            distance = nearest_front_position - current_position
            print(f"[INFO] 车辆 {vehicle_id} 的实际前车是 {nearest_front_id}，距离：{distance:.2f}m")
            
            # 检查距离是否满足最小安全距离
            if distance < D0:
                print(f"[ERROR] 与前车 {nearest_front_id} 距离不足：{distance:.2f}m，最小距离：{D0:.2f}m")
                return False
            
            # 检查是否有混合车道车辆群组在请求通信
            if requesting_vehicle_id:
                # 检查是否存在包含请求车辆的群组
                group_length = VEHICLE_LENGTH  # 默认单个车辆长度
                for group_key, group_vehicles in mixed_lane_groups.items():
                    if requesting_vehicle_id in group_vehicles:
                        # 计算群组长度
                        # 按位置排序群组车辆（位置大的在前，因为上游位置值大）
                        sorted_group = sorted(group_vehicles, key=lambda x: vehicle_positions.get(x, 0), reverse=True)
                        first_vehicle = sorted_group[0]  # 上游车辆（位置大）
                        last_vehicle = sorted_group[-1]  # 下游车辆（位置小）
                        if first_vehicle in vehicle_positions and last_vehicle in vehicle_positions:
                            first_position = vehicle_positions[first_vehicle]
                            last_position = vehicle_positions[last_vehicle]
                            # 正确计算群组长度（first_vehicle在上游，位置值大）
                            group_length = (first_position - last_position) + VEHICLE_LENGTH
                            if group_length < 0:
                                print(f"[ERROR] 群组长度计算错误：首车位置({first_position:.2f}m) < 尾车位置({last_position:.2f}m)")
                                group_length = abs(group_length)  # 仅用于错误恢复
                        break
                
                # 考虑群组长度的安全距离
                required_distance = 70.0 + group_length
                
                # 检查安全换道距离
                if distance < required_distance:
                    # 找到实际的后车（位置值小于当前车辆的车）
                    rear_vehicles = []
                    for vid in vehicle_positions:
                        if vid != vehicle_id and vehicle_positions[vid] < current_position:
                            rear_vehicles.append((vehicle_positions[vid], vid))
                    
                    nearest_rear_id = None
                    if rear_vehicles:
                        # 按位置值排序，找到最近的后车（位置值最大的后车）
                        rear_vehicles.sort()  # 位置值小的在前
                        nearest_rear_position, nearest_rear_id = rear_vehicles[-1]  # 最近的后车
                    
                    # 检查是否有请求通信的车辆
                    if requesting_vehicle_id:
                        # 检查请求车辆是否在当前车辆的前方
                        if requesting_vehicle_id in vehicle_positions:
                            req_position = vehicle_positions[requesting_vehicle_id]
                            if req_position > current_position:
                                # 请求车辆在前方
                                print(f"[DISTANCE] 车辆 {vehicle_id} 与前车 {nearest_front_id} 距离过近（{distance:.2f}m），小于最小安全换道距离（{required_distance:.2f}m），拒绝来自前方车辆 {requesting_vehicle_id} 的通信")
                                return False
                    
                    # 拒绝与其他车辆通信
                    rear_id_str = f"{nearest_rear_id}" if nearest_rear_id else "未知"
                    print(f"[DISTANCE] 车辆 {vehicle_id} 与后车 {rear_id_str} 距离过近（{distance:.2f}m），小于最小安全换道距离（{required_distance:.2f}m），拒绝通信")
                    return False
        # 如果没有前车，直接通过安全检查
        print(f"[INFO] 车辆 {vehicle_id} 前方无车辆，安全检查通过")

    return True


def vehicle_decelerate(v_current, decel_val=1.5, decel_time=2, is_mixed_lane=False):
    """减速控制"""
    # 根据车道类型选择最低速度限制
    if is_mixed_lane:
        min_speed = MIN_SPEED_MIXED
    else:
        min_speed = MIN_SPEED
    
    v_new = max(v_current - decel_val, min_speed)
    print(f"\n发出减速指令：车辆减速 {decel_val} m/s")
    if decel_time > 0:
        print(f"减速完成，等待 {decel_time} 秒后重新申请换道")
        time.sleep(decel_time)
        print(f"等待结束，当前车速：{v_new} m/s")
    else:
        print(f"减速完成，当前车速：{v_new} m/s")
    return v_new


def vehicle_accelerate(v_current, accel_val=1.5, accel_time=2, is_mixed_lane=False):
    """加速控制"""
    # 根据车道类型选择最高速度限制
    if is_mixed_lane:
        max_speed = MAX_SPEED_MIXED
    else:
        max_speed = MAX_SPEED
    
    v_new = min(v_current + accel_val, max_speed)
    print(f"\n发出加速指令：车辆加速 {accel_val} m/s")
    if accel_time > 0:
        print(f"加速完成，等待 {accel_time} 秒后重新申请换道")
        time.sleep(accel_time)
        print(f"等待结束，当前车速：{v_new} m/s")
    else:
        print(f"加速完成，当前车速：{v_new} m/s")
    return v_new


def dynamic_CLF_params(v1, v2, v3):
    """
    动态CLF参数
    :param v1: 专用车道前车速度
    :param v2: 混合车道欲变道车辆速度
    :param v3: 专用车道后车速度
    :return: (q1, q2, q3, q4, lam)
    """
    # 基于速度的权重计算
    # 速度越快，距离权重越高，速度差权重越低
    q1 = 0.1 + 0.01 * max(v1, v2)  # 前车距离权重
    q2 = 1.0 - 0.01 * min(v1, v2)  # 前车速度差权重
    q3 = 0.1 + 0.01 * max(v2, v3)  # 后车距离权重
    q4 = 1.0 - 0.01 * min(v2, v3)  # 后车速度差权重
    
    # 确保权重为正数
    q1 = max(0.01, q1)
    q2 = max(0.01, q2)
    q3 = max(0.01, q3)
    q4 = max(0.01, q4)
    
    # 基于速度的衰减率
    avg_speed = (v1 + v2 + v3) / 3
    lam = 0.1 + 0.001 * avg_speed  # 速度越快，衰减率越高
    lam = min(0.5, lam)  # 限制最大衰减率
    
    return q1, q2, q3, q4, lam

# ===================== 硬性条件约束检查 =====================
def check_hard_constraints(vehicle_id, is_mixed_lane=False):
    """
    检查车辆是否满足所有硬性条件约束
    :param vehicle_id: 车辆ID
    :param is_mixed_lane: 是否为混合车道车辆
    :return: 是否满足所有约束
    """
    if vehicle_id not in vehicle_speeds:
        print(f"[ERROR] 车辆 {vehicle_id} 速度信息不存在")
        return False
    
    current_speed = vehicle_speeds[vehicle_id]
    
    # 根据车道类型选择速度限制
    if is_mixed_lane:
        min_speed = MIN_SPEED_MIXED
        max_speed = MAX_SPEED_MIXED
    else:
        min_speed = MIN_SPEED
        max_speed = MAX_SPEED
    
    # 检查车速限制
    if current_speed < min_speed:
        print(f"[SPEED] 车辆 {vehicle_id} 速度低于最低限制，当前速度：{current_speed:.2f} m/s，最低限制：{min_speed:.2f} m/s")
        return False
    elif current_speed > max_speed:
        print(f"[SPEED] 车辆 {vehicle_id} 速度超过最高限制，当前速度：{current_speed:.2f} m/s，最高限制：{max_speed:.2f} m/s")
        return False
    
    # 检查与前车的速度比
    front_vehicle_id = vehicle_id - 1
    if front_vehicle_id in vehicle_speeds:
        front_speed = vehicle_speeds[front_vehicle_id]
        if current_speed > front_speed * SPEED_RATIO_LIMIT:
            print(f"[SPEED] 车辆 {vehicle_id} 速度超过前车的110%，当前速度：{current_speed:.2f} m/s，前车速度：{front_speed:.2f} m/s")
            return False
    
    # 检查与后车的速度比
    rear_vehicle_id = vehicle_id + 1
    if rear_vehicle_id in vehicle_speeds:
        rear_speed = vehicle_speeds[rear_vehicle_id]
        if rear_speed > current_speed * SPEED_RATIO_LIMIT:
            print(f"[SPEED] 后车 {rear_vehicle_id} 速度超过车辆 {vehicle_id} 的110%，后车速度：{rear_speed:.2f} m/s，当前速度：{current_speed:.2f} m/s")
            return False
    
    # 检查最小距离限制
    if vehicle_id in vehicle_positions:
        # 检查与前车的距离
        front_vehicle_id = vehicle_id - 1
        if front_vehicle_id in vehicle_positions:
            distance = vehicle_positions[vehicle_id] - vehicle_positions[front_vehicle_id]
            if distance < D0:
                print(f"[DISTANCE] 车辆 {vehicle_id} 与前车 {front_vehicle_id} 距离过近，当前距离：{distance:.2f} m，最小距离：{D0:.2f} m")
                return False
        
        # 检查与后车的距离
        rear_vehicle_id = vehicle_id + 1
        if rear_vehicle_id in vehicle_positions:
            distance = vehicle_positions[rear_vehicle_id] - vehicle_positions[vehicle_id]
            if distance < D0:
                print(f"[DISTANCE] 车辆 {vehicle_id} 与后车 {rear_vehicle_id} 距离过近，当前距离：{distance:.2f} m，最小距离：{D0:.2f} m")
                return False
    
    print(f"[OK] 车辆 {vehicle_id} 所有硬性条件约束检查完成")
    return True

def find_dedicated_lane_gap(vehicle_id):
    """
    为车辆找到合适的专用车道间隙
    :param vehicle_id: 混合车道车辆ID
    :return: (front_vehicle_id, rear_vehicle_id) 或 None
    """
    if vehicle_id not in vehicle_positions:
        print(f"[ERROR] 车辆 {vehicle_id} 位置信息不存在，无法找到专用车道间隙")
        return None
    
    vehicle_position = vehicle_positions[vehicle_id]
    
    # 收集所有专用车道车辆的位置
    dedicated_vehicles = []
    for vid, pos in vehicle_positions.items():
        # 假设专用车道车辆ID较小（1, 2, 3...），混合车道车辆ID较大（100+）
        if vid < 100:
            dedicated_vehicles.append((vid, pos))
    
    # 按位置排序（位置大的在前，因为上游位置值大）
    dedicated_vehicles.sort(key=lambda x: x[1], reverse=True)
    
    # 找到车辆所在的间隙
    for i in range(len(dedicated_vehicles) - 1):
        front_vid, front_pos = dedicated_vehicles[i]  # 前车在上游，位置大
        rear_vid, rear_pos = dedicated_vehicles[i + 1]  # 后车在下游，位置小
        
        if rear_pos < vehicle_position < front_pos:
            print(f"[GAP] 为车辆 {vehicle_id} 找到专用车道间隙：前车 {front_vid}（{front_pos:.2f}m），后车 {rear_vid}（{rear_pos:.2f}m）")
            # 确保前车ID小于后车ID（符合用户定义：ID越小越靠前）
            if front_vid > rear_vid:
                print(f"[GAP] 调整前后车顺序：前车 {rear_vid}，后车 {front_vid}")
                return rear_vid, front_vid
            return front_vid, rear_vid
    
    # 如果没有找到合适的间隙
    print(f"[GAP] 车辆 {vehicle_id} 未找到合适的专用车道间隙")
    return None

def reassign_removed_vehicles():
    """
    重新分配被移除的车辆，帮助它们找到合适的专用车道间隙
    """
    global removed_vehicles
    
    if not removed_vehicles:
        return
    
    print("\n===== 处理被移除的车辆 =====")
    vehicles_to_process = removed_vehicles.copy()
    removed_vehicles.clear()
    
    for vehicle_id in vehicles_to_process:
        print(f"\n处理被移除的车辆：{vehicle_id}")
        
        # 找到合适的专用车道间隙
        gap = find_dedicated_lane_gap(vehicle_id)
        if gap:
            front_vehicle_id, rear_vehicle_id = gap
            print(f"尝试与专用车道车辆 {front_vehicle_id} 和 {rear_vehicle_id} 建立通信")
            
            # 尝试建立通信
            success = establish_communication(vehicle_id, front_vehicle_id, rear_vehicle_id, max_attempts=3)
            if success:
                print(f"[SUCCESS] 车辆 {vehicle_id} 通信建立成功")
            else:
                print(f"[FAIL] 车辆 {vehicle_id} 通信建立失败，将再次加入移除列表")
                removed_vehicles.append(vehicle_id)
        else:
            print(f"[FAIL] 车辆 {vehicle_id} 未找到合适的专用车道间隙，将再次加入移除列表")
            removed_vehicles.append(vehicle_id)

def manage_mixed_lane_groups(v2_id, front_vehicle_id, rear_vehicle_id):
    """
    管理混合车道车辆群组
    :param v2_id: 混合车道CAV ID
    :param front_vehicle_id: 专用车道前车ID
    :param rear_vehicle_id: 专用车道后车ID
    :return: 群组信息（群组ID列表，群组长度）
    """
    # 检查是否已有相同前后车的群组
    group_key = (front_vehicle_id, rear_vehicle_id)
    
    # 检查专用车道前后车的位置
    if front_vehicle_id not in vehicle_positions or rear_vehicle_id not in vehicle_positions:
        print(f"[ERROR] 专用车道前后车位置信息不存在，无法组成群组")
        removed_vehicles.append(v2_id)
        return [v2_id], VEHICLE_LENGTH, v2_id
    
    front_position = vehicle_positions[front_vehicle_id]
    rear_position = vehicle_positions[rear_vehicle_id]
    
    # 确保前车位置大于后车位置（上游位置值大）
    if front_position <= rear_position:
        print(f"[ERROR] 专用车道前车位置（{front_position:.2f}m）小于或等于后车位置（{rear_position:.2f}m），无法组成群组")
        removed_vehicles.append(v2_id)
        return [v2_id], VEHICLE_LENGTH, v2_id
    
    # 检查当前车辆是否位于专用车道前后车之间
    if v2_id in vehicle_positions:
        v2_position = vehicle_positions[v2_id]
        if not (rear_position < v2_position < front_position):
            print(f"[GROUP] 当前车辆 {v2_id} 不在专用车道前后车之间，无法组成群组")
            removed_vehicles.append(v2_id)
            return [v2_id], VEHICLE_LENGTH, v2_id
    else:
        print(f"[ERROR] 当前车辆 {v2_id} 位置信息不存在，无法组成群组")
        removed_vehicles.append(v2_id)
        return [v2_id], VEHICLE_LENGTH, v2_id
    
    # 临时群组：包含当前车辆和可能的其他车辆
    temp_group = [v2_id]
    if group_key in mixed_lane_groups:
        # 只添加位于专用车道前后车之间的车辆
        for v in mixed_lane_groups[group_key]:
            if v != v2_id and v in vehicle_positions:
                vehicle_pos = vehicle_positions[v]
                if rear_position < vehicle_pos < front_position:
                    temp_group.append(v)
                else:
                    print(f"[GROUP] 车辆 {v} 不在专用车道前后车之间，从群组中移除")
                    removed_vehicles.append(v)
    
    # 按位置排序临时群组车辆（位置大的在前，因为上游位置值大）
    temp_group = sorted(temp_group, key=lambda x: vehicle_positions.get(x, 0), reverse=True)
    
    # 临时群组内车辆通信与状态调整
    if len(temp_group) > 1:
        print(f"[GROUP] 组成群组前的车辆状态调整：{temp_group}")
        
        # 计算临时群组平均速度
        total_speed = sum(vehicle_speeds.get(v, 25.0) for v in temp_group)
        avg_speed = total_speed / len(temp_group)
        
        # 调整临时群组内车辆速度和距离
        for i, vehicle in enumerate(temp_group):
            # 调整速度：保持在平均速度的0.5%以内
            current_speed = vehicle_speeds.get(vehicle, 25.0)
            speed_diff = abs(current_speed - avg_speed)
            max_speed_diff = avg_speed * 0.005  # 0.5%
            
            if speed_diff > max_speed_diff:
                # 调整速度到平均速度
                if current_speed > avg_speed:
                    # 需要减速
                    print(f"[GROUP] 调整车辆 {vehicle} 速度：{current_speed:.2f} → {avg_speed:.2f} m/s（平均速度：{avg_speed:.2f} m/s）")
                    new_speed = vehicle_decelerate(current_speed, decel_val=abs(current_speed - avg_speed), decel_time=0, is_mixed_lane=True)
                else:
                    # 需要加速
                    print(f"[GROUP] 调整车辆 {vehicle} 速度：{current_speed:.2f} → {avg_speed:.2f} m/s（平均速度：{avg_speed:.2f} m/s）")
                    new_speed = vehicle_accelerate(current_speed, accel_val=abs(avg_speed - current_speed), accel_time=0, is_mixed_lane=True)
                # 确保不超过混合车道速度限制
                new_speed = max(MIN_SPEED_MIXED, min(MAX_SPEED_MIXED, new_speed))
                vehicle_speeds[vehicle] = new_speed
            
            # 调整与前车的距离（如果不是第一辆车）
            if i > 0:
                front_vehicle = temp_group[i-1]
                if front_vehicle in vehicle_positions and vehicle in vehicle_positions:
                    # 根据坐标系计算距离：前车ID小，位置值大（上游）
                    # 距离 = 前车位置 - 当前车辆位置（应为正值）
                    distance = vehicle_positions[front_vehicle] - vehicle_positions[vehicle]
                    
                    # 检查距离是否为负值（位置关系错误）
                    if distance < 0:
                        print(f"[ERROR] 群组内位置关系错误：车辆 {vehicle} 位置({vehicle_positions[vehicle]:.2f}m) > 前车 {front_vehicle} 位置({vehicle_positions[front_vehicle]:.2f}m)")
                        continue
                    
                    if distance < 50.0:
                        # 距离过小，需要减速
                        print(f"[GROUP] 车辆 {vehicle} 与前车 {front_vehicle} 距离过小：{distance:.2f}m，执行减速")
                        current_speed = vehicle_speeds.get(vehicle, 25.0)
                        new_speed = vehicle_decelerate(current_speed, decel_val=1.0, decel_time=0, is_mixed_lane=True)
                        vehicle_speeds[vehicle] = new_speed
                    elif distance > 60.0:
                        # 距离过大，需要加速
                        print(f"[GROUP] 车辆 {vehicle} 与前车 {front_vehicle} 距离过大：{distance:.2f}m，执行加速")
                        current_speed = vehicle_speeds.get(vehicle, 25.0)
                        new_speed = vehicle_accelerate(current_speed, accel_val=1.0, accel_time=0, is_mixed_lane=True)
                        vehicle_speeds[vehicle] = new_speed
                    else:
                        # 距离合适
                        print(f"[GROUP] 车辆 {vehicle} 与前车 {front_vehicle} 距离合适：{distance:.2f}m")
    
    # 状态调整完成后，正式组成群组
    if group_key not in mixed_lane_groups:
        # 创建新群组
        mixed_lane_groups[group_key] = temp_group
    else:
        # 更新群组，只保留临时群组中的车辆
        mixed_lane_groups[group_key] = temp_group
    
    # 按位置排序群组车辆（位置大的在前，因为上游位置值大）
    group_vehicles = sorted(mixed_lane_groups[group_key], key=lambda x: vehicle_positions.get(x, 0), reverse=True)
    mixed_lane_groups[group_key] = group_vehicles
    
    # 确定核心车辆
    core_vehicle = v2_id  # 默认核心车辆
    if len(group_vehicles) > 1:
        # 根据群组车辆数量确定核心车辆
        if len(group_vehicles) % 2 == 1:
            # 奇数数量，选择正中心车辆
            core_index = len(group_vehicles) // 2
            core_vehicle = group_vehicles[core_index]
            print(f"[GROUP] 群组车辆数量为奇数，选择正中心车辆 {core_vehicle} 作为核心车辆")
        else:
            # 偶数数量，选择中间两辆车中靠后的那辆
            core_index = len(group_vehicles) // 2
            core_vehicle = group_vehicles[core_index]
            print(f"[GROUP] 群组车辆数量为偶数，选择中间靠后车辆 {core_vehicle} 作为核心车辆")
    
    # 计算群组长度：最前面车辆车头到最后面车辆车尾的距离
    if len(group_vehicles) > 0:
        first_vehicle = group_vehicles[0]  # 上游车辆（位置大）
        last_vehicle = group_vehicles[-1]  # 下游车辆（位置小）
        if first_vehicle in vehicle_positions and last_vehicle in vehicle_positions:
            # 假设车头位置 = 车辆位置
            first_position = vehicle_positions[first_vehicle]
            last_position = vehicle_positions[last_vehicle]
            # 群组长度 = 第一辆车位置（上游） - 最后一辆车位置（下游） + 车长
            group_length = first_position - last_position + VEHICLE_LENGTH
        else:
            # 如果没有位置信息，使用默认长度
            group_length = len(group_vehicles) * VEHICLE_LENGTH
    else:
        group_length = 0
    
    print(f"[GROUP] 混合车道车辆群组：{group_vehicles}，核心车辆：{core_vehicle}，群组长度：{group_length:.2f} m")
    return group_vehicles, group_length, core_vehicle

# ===================== 模块0：车辆通信管理 =====================

def establish_communication(v2_id, front_vehicle_id, rear_vehicle_id, max_attempts=5, _recursion_depth=0):
    """
    建立混合车道CAV与专用车道CAV的通信
    :param v2_id: 混合车道CAV ID
    :param front_vehicle_id: 专用车道前车ID
    :param rear_vehicle_id: 专用车道后车ID
    :param max_attempts: 最大尝试次数
    :param _recursion_depth: 递归深度（内部使用，请勿传入）
    :return: (通信是否成功, 前车与欲变道车辆距离, 欲变道车辆与后车距离)
    """
    # 递归深度保护
    MAX_RECURSION_DEPTH = 10
    if _recursion_depth >= MAX_RECURSION_DEPTH:
        print(f"[ERROR] 递归深度超过最大限制({MAX_RECURSION_DEPTH})，停止尝试建立通信")
        return False, 0, 0
    
    # 检查发起通信的车辆是否在混合车道
    v2_lane = vehicle_lanes.get(v2_id, 'mixed')  # 默认在混合车道
    if v2_lane != 'mixed':
        print(f"[ERROR] 只有混合车道的车辆可以发起通信，车辆 {v2_id} 当前在 {v2_lane} 车道")
        return False, 0, 0
    
    # 检查目标车辆是否在专用车道
    front_lane = vehicle_lanes.get(front_vehicle_id, 'dedicated')  # 默认在专用车道
    rear_lane = vehicle_lanes.get(rear_vehicle_id, 'dedicated')  # 默认在专用车道
    if front_lane != 'dedicated' or rear_lane != 'dedicated':
        print(f"[ERROR] 只能与专用车道的车辆建立通信，前车 {front_vehicle_id} 在 {front_lane} 车道，后车 {rear_vehicle_id} 在 {rear_lane} 车道")
        return False, 0, 0
    
    attempt = 0
    current_speed = 25.0  # 初始速度
    min_speed = MIN_SPEED_MIXED  # 混合车道最低速度
    # 初始化返回值
    s1 = 0.0
    s2 = 0.0
    
    # 初始化车辆速度和位置
    if v2_id not in vehicle_speeds:
        vehicle_speeds[v2_id] = current_speed
    if front_vehicle_id not in vehicle_speeds:
        vehicle_speeds[front_vehicle_id] = 30.0  # 假设专用车道前车速度为30m/s
    if rear_vehicle_id not in vehicle_speeds:
        vehicle_speeds[rear_vehicle_id] = 28.0  # 假设专用车道后车速度为28m/s
    
    # 初始化车辆车道从属（如果不存在）
    if v2_id not in vehicle_lanes:
        vehicle_lanes[v2_id] = 'mixed'
    if front_vehicle_id not in vehicle_lanes:
        vehicle_lanes[front_vehicle_id] = 'dedicated'
    if rear_vehicle_id not in vehicle_lanes:
        vehicle_lanes[rear_vehicle_id] = 'dedicated'
    
    if v2_id not in vehicle_positions:
        vehicle_positions[v2_id] = 150.0
    if front_vehicle_id not in vehicle_positions:
        vehicle_positions[front_vehicle_id] = 200.0  # 前车ID小，在上游，位置值大
    if rear_vehicle_id not in vehicle_positions:
        vehicle_positions[rear_vehicle_id] = 100.0  # 后车ID大，在下游，位置值小
    
    # 管理混合车道车辆群组
    group_vehicles, group_length, core_vehicle = manage_mixed_lane_groups(v2_id, front_vehicle_id, rear_vehicle_id)
    
    # 检查所有相关车辆的硬性条件约束
    print("\n===== 检查硬性条件约束 =====")
    check_hard_constraints(front_vehicle_id, is_mixed_lane=False)  # 专用车道前车
    for vehicle in group_vehicles:
        check_hard_constraints(vehicle, is_mixed_lane=True)  # 混合车道CAV群组
    check_hard_constraints(rear_vehicle_id, is_mixed_lane=False)  # 专用车道后车
    
    while attempt < max_attempts:
        attempt += 1
        print(f"\n===== 开始建立车辆通信（尝试 {attempt}/{max_attempts}）=====")
        print(f"混合车道CAV {v2_id} 正在尝试与专用车道CAV建立通信...")
        print(f"当前速度：{current_speed:.2f} m/s")
        
        # 检查前车是否可用
        front_available = is_vehicle_available(front_vehicle_id, v2_id)
        if not front_available:
            # 不打印，因为is_vehicle_available已经打印了原因
            pass
        
        # 检查后车是否可用
        rear_available = is_vehicle_available(rear_vehicle_id, v2_id)
        if not rear_available:
            # 不打印，因为is_vehicle_available已经打印了原因
            pass
        
        # 尝试调整群组大小以满足安全距离要求
        original_group = group_vehicles.copy()
        adjusted_group = group_vehicles.copy()
        
        while not (front_available and rear_available) and len(adjusted_group) > 0:
            print(f"[GROUP] 专用车道前后车距不满足最小换道安全距离，当前群组：{adjusted_group}")
            
            # 首先尝试移出最后面的车辆
            if len(adjusted_group) > 1:
                removed_vehicle = adjusted_group.pop()
                print(f"[GROUP] 移出群组最后面的车辆：{removed_vehicle}")
                # 将被移除的车辆添加到移除列表
                removed_vehicles.append(removed_vehicle)
                # 临时更新群组
                temp_group_key = (front_vehicle_id, rear_vehicle_id)
                mixed_lane_groups[temp_group_key] = adjusted_group
                # 重新计算群组长度
                if len(adjusted_group) > 0:
                    # 按位置排序调整后的群组（位置大的在前，因为上游位置值大）
                    sorted_adjusted = sorted(adjusted_group, key=lambda x: vehicle_positions.get(x, 0), reverse=True)
                    first_vehicle = sorted_adjusted[0]  # 上游车辆（位置大）
                    last_vehicle = sorted_adjusted[-1]  # 下游车辆（位置小）
                    if first_vehicle in vehicle_positions and last_vehicle in vehicle_positions:
                        first_position = vehicle_positions[first_vehicle]
                        last_position = vehicle_positions[last_vehicle]
                        # 正确计算：首车在上游（位置值大），尾车在下游（位置值小）
                        group_length = first_position - last_position + VEHICLE_LENGTH
                    else:
                        group_length = len(adjusted_group) * VEHICLE_LENGTH
                    print(f"[GROUP] 新群组：{adjusted_group}，群组长度：{group_length:.2f} m")
                # 重新检查前后车是否可用
                front_available = is_vehicle_available(front_vehicle_id, adjusted_group[0] if adjusted_group else v2_id)
                rear_available = is_vehicle_available(rear_vehicle_id, adjusted_group[0] if adjusted_group else v2_id)
                
                # 如果仍然不满足条件，尝试移出最前面的车辆
                if not (front_available and rear_available) and len(adjusted_group) > 1:
                    removed_vehicle = adjusted_group.pop(0)
                    print(f"[GROUP] 移出群组最前面的车辆：{removed_vehicle}")
                    # 将被移除的车辆添加到移除列表
                    removed_vehicles.append(removed_vehicle)
                    # 临时更新群组
                    mixed_lane_groups[temp_group_key] = adjusted_group
                    # 重新计算群组长度
                    if len(adjusted_group) > 0:
                        # 按位置排序调整后的群组（位置大的在前，因为上游位置值大）
                        sorted_adjusted = sorted(adjusted_group, key=lambda x: vehicle_positions.get(x, 0), reverse=True)
                        first_vehicle = sorted_adjusted[0]  # 上游车辆（位置大）
                        last_vehicle = sorted_adjusted[-1]  # 下游车辆（位置小）
                        if first_vehicle in vehicle_positions and last_vehicle in vehicle_positions:
                            first_position = vehicle_positions[first_vehicle]
                            last_position = vehicle_positions[last_vehicle]
                            # 正确计算：首车在上游（位置值大），尾车在下游（位置值小）
                            group_length = first_position - last_position + VEHICLE_LENGTH
                        else:
                            group_length = len(adjusted_group) * VEHICLE_LENGTH
                        print(f"[GROUP] 新群组：{adjusted_group}，群组长度：{group_length:.2f} m")
                    # 重新检查前后车是否可用
                    front_available = is_vehicle_available(front_vehicle_id, adjusted_group[0] if adjusted_group else v2_id)
                    rear_available = is_vehicle_available(rear_vehicle_id, adjusted_group[0] if adjusted_group else v2_id)
            else:
                # 群组只剩下一辆车，仍然不满足条件
                print(f"[GROUP] 群组只剩下一辆车，仍然不满足条件")
                break
        
        # 如果调整后群组为空，使用原始群组
        if len(adjusted_group) == 0:
            adjusted_group = original_group
            print(f"[GROUP] 调整失败，使用原始群组：{adjusted_group}")
        else:
            # 更新群组
            group_vehicles = adjusted_group
            group_key = (front_vehicle_id, rear_vehicle_id)
            mixed_lane_groups[group_key] = group_vehicles
            print(f"[GROUP] 调整后的群组：{group_vehicles}")
        
        # 尝试与当前前后车建立通信
        if front_available and rear_available:
            # 模拟通信建立过程
            print(f"步骤1：发送通信请求给前车 {front_vehicle_id}")
            time.sleep(0.2)
            
            # 模拟通信成功率
            front_communication_success = random.random() > 0.1  # 90%成功率
            if front_communication_success:
                print(f"[OK] 与前车 {front_vehicle_id} 通信成功")
            else:
                print(f"[FAIL] 与前车 {front_vehicle_id} 通信失败")
                # 检查是否为群组情况
                is_group = len(group_vehicles) > 1
                if is_group:
                    # 群组情况，保持原速行驶，继续尝试建立通信
                    print("[INFO] 群组情况，保持原速行驶，继续尝试建立通信")
                    print("[INFO] 等待1秒后重新尝试...")
                    time.sleep(1)
                else:
                    # 单个车辆情况，执行减速并尝试与下游车辆建立通信
                    print("[INFO] 单个车辆被前车拒绝，执行减速并尝试与下游车辆建立通信")
                    current_speed = vehicle_decelerate(current_speed, decel_val=1.5, decel_time=1, is_mixed_lane=True)
                    # 尝试与下游车辆建立通信
                    print("[INFO] 尝试与下游车辆建立通信...")
                    downstream_vehicle_id = rear_vehicle_id + 1
                    if downstream_vehicle_id > 0:
                        success, s1, s2 = establish_communication(v2_id, rear_vehicle_id, downstream_vehicle_id, max_attempts - attempt, _recursion_depth + 1)
                        if success:
                            return success, s1, s2
                continue
            
            print(f"步骤2：发送通信请求给后车 {rear_vehicle_id}")
            time.sleep(0.2)
            
            rear_communication_success = random.random() > 0.1  # 90%成功率
            if rear_communication_success:
                print(f"[OK] 与后车 {rear_vehicle_id} 通信成功")
            else:
                print(f"[FAIL] 与后车 {rear_vehicle_id} 通信失败")
                # 检查是否为群组情况
                is_group = len(group_vehicles) > 1
                if is_group:
                    # 群组情况，保持原速行驶，继续尝试建立通信
                    print("[INFO] 群组情况，保持原速行驶，继续尝试建立通信")
                    print("[INFO] 等待1秒后重新尝试...")
                    time.sleep(1)
                else:
                    # 单个车辆情况，执行加速并尝试与上游车辆建立通信
                    print("[INFO] 单个车辆被后车拒绝，执行加速并尝试与上游车辆建立通信")
                    current_speed = vehicle_accelerate(current_speed, accel_val=1.5, accel_time=1, is_mixed_lane=True)
                    # 尝试与上游车辆建立通信
                    print("[INFO] 尝试与上游车辆建立通信...")
                    upstream_vehicle_id = front_vehicle_id - 1
                    if upstream_vehicle_id > 0:
                        success, s1, s2 = establish_communication(v2_id, upstream_vehicle_id, front_vehicle_id, max_attempts - attempt, _recursion_depth + 1)
                        if success:
                            return success, s1, s2
                continue
            
            print(f"步骤3：交换车辆状态信息")
            time.sleep(0.2)
            
            # 实时交换车辆状态信息，包括速度、加速度和位置
            # 从全局变量中获取实时信息，如果不存在则使用默认值
            if front_vehicle_id not in vehicle_speeds:
                vehicle_speeds[front_vehicle_id] = 20.0  # 默认值
            if rear_vehicle_id not in vehicle_speeds:
                vehicle_speeds[rear_vehicle_id] = 18.0  # 默认值
            if v2_id not in vehicle_speeds:
                vehicle_speeds[v2_id] = current_speed  # 使用当前速度
            
            # 实时加速度信息，默认值为0
            if front_vehicle_id not in vehicle_accelerations:
                vehicle_accelerations[front_vehicle_id] = 0.0
            if rear_vehicle_id not in vehicle_accelerations:
                vehicle_accelerations[rear_vehicle_id] = 0.0
            if v2_id not in vehicle_accelerations:
                vehicle_accelerations[v2_id] = 0.0
            
            # 实时位置信息
            if front_vehicle_id not in vehicle_positions:
                vehicle_positions[front_vehicle_id] = 200.0  # 前车ID小，在上游，位置值大
            if rear_vehicle_id not in vehicle_positions:
                vehicle_positions[rear_vehicle_id] = 100.0  # 后车ID大，在下游，位置值小
            if v2_id not in vehicle_positions:
                vehicle_positions[v2_id] = 150.0  # 默认值
            
            # 实时更新车辆位置（使用时间同步更新）
            update_multiple_vehicles_positions([front_vehicle_id, rear_vehicle_id, v2_id], 0.1)  # 同步更新0.1秒
            
            # 计算车辆之间的距离（根据坐标系定义：上游位置大，下游位置小）
            # 前车与后车距离：前车位置 - 后车位置
            distance_front_rear = vehicle_positions[front_vehicle_id] - vehicle_positions[rear_vehicle_id]
            # 前车与欲变道车辆距离：前车位置 - 欲变道车辆位置
            s1 = vehicle_positions[front_vehicle_id] - vehicle_positions[v2_id]
            # 欲变道车辆与后车距离：欲变道车辆位置 - 后车位置
            s2 = vehicle_positions[v2_id] - vehicle_positions[rear_vehicle_id]
            
            print("[OK] 车辆状态信息交换完成")
            print(f"[INFO] 前车 {front_vehicle_id} 速度：{vehicle_speeds[front_vehicle_id]:.2f} m/s，加速度：{vehicle_accelerations[front_vehicle_id]:.2f} m/s^2，车道：{vehicle_lanes.get(front_vehicle_id, 'dedicated')}")
            print(f"[INFO] 后车 {rear_vehicle_id} 速度：{vehicle_speeds[rear_vehicle_id]:.2f} m/s，加速度：{vehicle_accelerations[rear_vehicle_id]:.2f} m/s^2，车道：{vehicle_lanes.get(rear_vehicle_id, 'dedicated')}")
            print(f"[INFO] 欲变道车辆 {v2_id} 速度：{vehicle_speeds[v2_id]:.2f} m/s，加速度：{vehicle_accelerations[v2_id]:.2f} m/s^2，车道：{vehicle_lanes.get(v2_id, 'mixed')}")
            print(f"[INFO] 前车 {front_vehicle_id} 位置：{vehicle_positions[front_vehicle_id]:.2f} m")
            print(f"[INFO] 后车 {rear_vehicle_id} 位置：{vehicle_positions[rear_vehicle_id]:.2f} m")
            print(f"[INFO] 欲变道车辆 {v2_id} 位置：{vehicle_positions[v2_id]:.2f} m")
            print(f"[INFO] 前车与后车距离：{distance_front_rear:.2f} m")
            print(f"[INFO] 前车与欲变道车辆距离：{s1:.2f} m")
            print(f"[INFO] 欲变道车辆与后车距离：{s2:.2f} m")
            
            # 计算专用车道前车与后车的中点位置（根据坐标系定义：上游位置大，下游位置小）
            midpoint = (vehicle_positions[front_vehicle_id] + vehicle_positions[rear_vehicle_id]) / 2
            print(f"[INFO] 专用车道前车与后车的中点位置：{midpoint:.2f} m")
            
            # 获取核心车辆的当前位置
            if core_vehicle in vehicle_positions:
                core_position = vehicle_positions[core_vehicle]
                print(f"[INFO] 核心车辆 {core_vehicle} 当前位置：{core_position:.2f} m")
            else:
                # 如果核心车辆位置信息不存在，使用默认位置
                core_position = 150.0
                vehicle_positions[core_vehicle] = core_position
                print(f"[INFO] 核心车辆 {core_vehicle} 位置信息不存在，使用默认位置：{core_position:.2f} m")
            
            # 比较核心车辆位置与中点位置并调整速度
            if core_position > midpoint:
                # 核心车辆在中点位置前面（上游），需要减速
                print(f"[POSITION] 核心车辆 {core_vehicle} 在中点位置前面，执行减速")
                current_speed = vehicle_decelerate(current_speed, decel_val=1.0, decel_time=0, is_mixed_lane=True)
                # 更新核心车辆速度
                vehicle_speeds[core_vehicle] = current_speed
            else:
                # 核心车辆在中点位置后面（下游），需要加速
                print(f"[POSITION] 核心车辆 {core_vehicle} 在中点位置后面，执行加速")
                current_speed = vehicle_accelerate(current_speed, accel_val=1.0, accel_time=0, is_mixed_lane=True)
                # 更新核心车辆速度
                vehicle_speeds[core_vehicle] = current_speed
            
            # 设置通信状态
            for vehicle in group_vehicles:
                set_vehicle_communication(vehicle, True)
                # 更新车辆车道从属为专用车道
                vehicle_lanes[vehicle] = 'dedicated'
                print(f"[LANE] 车辆 {vehicle} 车道从属已更新为专用车道")
            set_vehicle_communication(front_vehicle_id, True)
            set_vehicle_communication(rear_vehicle_id, True)
            
            print(f"[OK] 所有通信建立成功，开始执行换道流程")
            
            # 执行换道控制流程
            success = lane_change_control(
                front_vehicle_id, core_vehicle, rear_vehicle_id,
                group_vehicles=group_vehicles
            )
            
            return success, s1, s2
        
        # 如果前后车都不可用，尝试其他间隙
        if not front_available and not rear_available:
            print("[FAIL] 前后车都不可用，尝试其他间隙...")
            # 检查是否为群组情况
            is_group = len(group_vehicles) > 1
            if is_group:
                # 群组情况，保持原速行驶，继续尝试建立通信
                print("[INFO] 群组情况，保持原速行驶，继续尝试建立通信")
                print("[INFO] 等待1秒后重新尝试...")
                time.sleep(1)
            else:
                # 单个车辆情况，执行减速并重新尝试
                print("[INFO] 单个车辆前后车都不可用，执行减速并重新尝试")
                current_speed = vehicle_decelerate(current_speed, decel_val=1.5, decel_time=1, is_mixed_lane=True)
            continue
        
        # 如果前车不可用，尝试与下游车辆建立通信
        if not front_available:
            # 检查是否为群组情况
            is_group = len(group_vehicles) > 1
            if is_group:
                # 群组情况，保持原速行驶，继续尝试建立通信
                print("[INFO] 群组情况，保持原速行驶，继续尝试建立通信")
                print("[INFO] 尝试与下游车辆建立通信...")
                downstream_vehicle_id = rear_vehicle_id + 1
                if downstream_vehicle_id > 0:
                    success, s1, s2 = establish_communication(v2_id, rear_vehicle_id, downstream_vehicle_id, max_attempts - attempt, _recursion_depth + 1)
                    if success:
                        return success, s1, s2
            else:
                # 单个车辆情况，执行减速并尝试与下游车辆建立通信
                print("[INFO] 单个车辆前车不可用，执行减速并尝试与下游车辆建立通信")
                current_speed = vehicle_decelerate(current_speed, decel_val=1.5, decel_time=1, is_mixed_lane=True)
                # 尝试与下游车辆建立通信
                print("[INFO] 尝试与下游车辆建立通信...")
                downstream_vehicle_id = rear_vehicle_id + 1
                if downstream_vehicle_id > 0:
                    success, s1, s2 = establish_communication(v2_id, rear_vehicle_id, downstream_vehicle_id, max_attempts - attempt, _recursion_depth + 1)
                    if success:
                        return success, s1, s2
            continue
        
        # 如果后车不可用，尝试与上游车辆建立通信
        if not rear_available:
            # 检查是否为群组情况
            is_group = len(group_vehicles) > 1
            if is_group:
                # 群组情况，保持原速行驶，继续尝试建立通信
                print("[INFO] 群组情况，保持原速行驶，继续尝试建立通信")
                print("[INFO] 尝试与上游车辆建立通信...")
                upstream_vehicle_id = front_vehicle_id - 1
                if upstream_vehicle_id > 0:
                    success, s1, s2 = establish_communication(v2_id, upstream_vehicle_id, front_vehicle_id, max_attempts - attempt, _recursion_depth + 1)
                    if success:
                        return success, s1, s2
            else:
                # 单个车辆情况，执行加速并尝试与上游车辆建立通信
                print("[INFO] 单个车辆后车不可用，执行加速并尝试与上游车辆建立通信")
                current_speed = vehicle_accelerate(current_speed, accel_val=1.5, accel_time=1, is_mixed_lane=True)
                # 尝试与上游车辆建立通信
                print("[INFO] 尝试与上游车辆建立通信...")
                upstream_vehicle_id = front_vehicle_id - 1
                if upstream_vehicle_id > 0:
                    success, s1, s2 = establish_communication(v2_id, upstream_vehicle_id, front_vehicle_id, max_attempts - attempt, _recursion_depth + 1)
                    if success:
                        return success, s1, s2
            continue
    
    # 处理群组通信失败的特殊情况
    is_group = len(group_vehicles) > 1
    if is_group:
        if len(group_vehicles) >= 3:
            # 群组内车辆数量大于等于3，移出最前面和最后面的车辆
            print("[GROUP] 群组通信失败，车辆数量大于等于3，移出最前面和最后面的车辆")
            if len(group_vehicles) > 2:
                # 移出最前面的车辆
                first_removed = group_vehicles.pop(0)
                print(f"[GROUP] 移出群组最前面的车辆：{first_removed}")
                removed_vehicles.append(first_removed)
                # 移出最后面的车辆
                last_removed = group_vehicles.pop()
                print(f"[GROUP] 移出群组最后面的车辆：{last_removed}")
                removed_vehicles.append(last_removed)
                # 更新群组
                group_key = (front_vehicle_id, rear_vehicle_id)
                mixed_lane_groups[group_key] = group_vehicles
                print(f"[GROUP] 剩余群组：{group_vehicles}")
                # 剩余车辆直接执行换道操作
                print("[GROUP] 剩余车辆直接执行换道操作")
                # 设置剩余车辆的通信状态
                for vehicle in group_vehicles:
                    set_vehicle_communication(vehicle, True)
                    # 更新车辆车道从属为专用车道
                    vehicle_lanes[vehicle] = 'dedicated'
                    print(f"[LANE] 车辆 {vehicle} 车道从属已更新为专用车道")
                set_vehicle_communication(front_vehicle_id, True)
                set_vehicle_communication(rear_vehicle_id, True)
                print("[OK] 剩余车辆通信状态已设置，开始执行换道流程")
                return True, s1, s2
        elif len(group_vehicles) == 2:
            # 群组内车辆为2辆，移出所有车辆
            print("[GROUP] 群组通信失败，车辆数量为2，移出所有车辆")
            while group_vehicles:
                removed_vehicle = group_vehicles.pop()
                print(f"[GROUP] 移出车辆：{removed_vehicle}")
                removed_vehicles.append(removed_vehicle)
            # 清除群组
            group_key = (front_vehicle_id, rear_vehicle_id)
            if group_key in mixed_lane_groups:
                del mixed_lane_groups[group_key]
    
    print("[FAIL] 达到最大尝试次数，暂时放弃换道")
    return False, s1, s2

def terminate_communication(v2_id, front_vehicle_id, rear_vehicle_id):
    """
    终止混合车道CAV与专用车道CAV的通信
    :param v2_id: 混合车道CAV ID
    :param front_vehicle_id: 专用车道前车ID
    :param rear_vehicle_id: 专用车道后车ID
    """
    print(f"\n===== 终止车辆通信 =====")
    print(f"混合车道CAV {v2_id} 正在终止与专用车道CAV的通信...")
    
    # 检查是否存在包含该车辆的群组
    group_vehicles = [v2_id]  # 默认只包含当前车辆
    group_key = (front_vehicle_id, rear_vehicle_id)
    if group_key in mixed_lane_groups:
        group_vehicles = mixed_lane_groups[group_key]
    
    # 重置通信状态
    for vehicle in group_vehicles:
        set_vehicle_communication(vehicle, False)
    set_vehicle_communication(front_vehicle_id, False)
    set_vehicle_communication(rear_vehicle_id, False)
    
    print("[OK] 通信已终止")




# ===================== 模块5：CLF-CBF-QP最优控制=====================
def calculate_lane_change_control(
    s1, s2,
    front_vehicle_id, core_vehicle_id, rear_vehicle_id,
    dt=0.1,
    target_gap_front=TARGET_LANE_CHANGE_GAP,
    target_gap_rear=TARGET_LANE_CHANGE_GAP,
    min_safe_gap=MIN_CONTROL_SAFE_GAP,
    v2_min=MIN_SPEED_MIXED,
    v2_max=MAX_SPEED_MIXED,
    v3_min=MIN_SPEED,
    v3_max=MAX_SPEED,
    a2_min=MIN_ACCELERATION,
    a2_max=MAX_ACCELERATION,
    a3_min=MIN_ACCELERATION,
    a3_max=MAX_ACCELERATION
):
    """
    根据论文中的三车模型构建控制器：
    1号车（前车）速度恒定；
    2号车（核心车辆）和3号车（后车）为受控车辆。
    使用一步预测状态构建QP，避免把目标间距误当成当前时刻硬约束。
    """
    v1 = vehicle_speeds.get(front_vehicle_id, 30.0)
    v2 = vehicle_speeds.get(core_vehicle_id, 25.0)
    v3 = vehicle_speeds.get(rear_vehicle_id, 28.0)

    delta_v1 = v1 - v2
    delta_v2 = v2 - v3
    q1, q2, q3, q4, lam = dynamic_CLF_params(v1, v2, v3)

    print(f"[INFO] 前车恒速参考：v1={v1:.2f} m/s")
    print(f"[INFO] 受控车辆速度：v2={v2:.2f} m/s, v3={v3:.2f} m/s")
    print(f"[INFO] 当前距离：s1={s1:.2f} m, s2={s2:.2f} m")

    a2 = cp.Variable()
    a3 = cp.Variable()
    slack_front = cp.Variable(nonneg=True)
    slack_rear = cp.Variable(nonneg=True)

    v2_next = v2 + a2 * dt
    v3_next = v3 + a3 * dt
    s1_next = s1 + delta_v1 * dt - 0.5 * a2 * (dt ** 2)
    s2_next = s2 + delta_v2 * dt + 0.5 * (a2 - a3) * (dt ** 2)

    e1_next = s1_next - target_gap_front
    e2_next = s2_next - target_gap_rear
    constraints = [
        s1_next + slack_front >= min_safe_gap,
        s2_next + slack_rear >= min_safe_gap,
        v2_next >= v2_min,
        v2_next <= v2_max,
        v3_next >= v3_min,
        v3_next <= v3_max,
        a2 >= a2_min,
        a2 <= a2_max,
        a3 >= a3_min,
        a3 <= a3_max
    ]

    objective = cp.Minimize(
        8.0 * q1 * cp.square(e1_next) +
        8.0 * q3 * cp.square(e2_next) +
        1.0 * (cp.square(a2) + cp.square(a3)) +
        0.5 * cp.square(v2_next - v3_next) +
        50.0 * (cp.square(slack_front) + cp.square(slack_rear))
    )

    prob = cp.Problem(objective, constraints)
    solved = False
    for solver in (cp.OSQP, cp.SCS):
        try:
            prob.solve(solver=solver, verbose=False)
        except Exception as exc:
            print(f"[WARNING] 求解器 {solver} 运行失败：{exc}")
            continue
        if prob.status in ("optimal", "optimal_inaccurate"):
            solved = True
            break

    if not solved:
        print(f"[WARNING] QP求解失败，状态: {prob.status}，采用平滑回退策略")
        if s2 < min_safe_gap:
            a2_val = 0.3
            a3_val = -0.5
            fallback_reason = "后向安全间距不足，核心车辆轻微加速、后车轻微减速"
        elif s1 < min_safe_gap:
            a2_val = -0.5
            a3_val = 0.0
            fallback_reason = "前向安全间距不足，核心车辆轻微减速"
        elif s1 > target_gap_front and s2 < target_gap_rear:
            a2_val = 0.2
            a3_val = -0.2
            fallback_reason = "前距偏大且后距偏小，收紧队形"
        else:
            a2_val = 0.0
            a3_val = 0.0
            fallback_reason = "保持当前状态"

        a2_val = max(a2_min, min(a2_max, a2_val))
        a3_val = max(a3_min, min(a3_max, a3_val))
        s1_next_val = s1 + delta_v1 * dt - 0.5 * a2_val * (dt ** 2)
        s2_next_val = s2 + delta_v2 * dt + 0.5 * (a2_val - a3_val) * (dt ** 2)
        objective_value = None
        print(f"[INFO] 回退策略：{fallback_reason}")
    else:
        a2_val = float(a2.value) if a2.value is not None else 0.0
        a3_val = float(a3.value) if a3.value is not None else 0.0
        s1_next_val = float(s1_next.value) if s1_next.value is not None else s1
        s2_next_val = float(s2_next.value) if s2_next.value is not None else s2
        objective_value = float(prob.value) if prob.value is not None else None

    return {
        "a2": round(a2_val, 3),
        "a3": round(a3_val, 3),
        "s1_next": round(s1_next_val, 3),
        "s2_next": round(s2_next_val, 3),
        "delta_v1": round(delta_v1, 3),
        "delta_v2": round(delta_v2, 3),
        "q1": q1,
        "q2": q2,
        "q3": q3,
        "q4": q4,
        "lam": lam,
        "slack_front": round(float(slack_front.value), 3) if slack_front.value is not None else None,
        "slack_rear": round(float(slack_rear.value), 3) if slack_rear.value is not None else None,
        "status": prob.status,
        "objective_value": objective_value
    }

# ===================== 模块6：换道控制流程=====================

def lane_change_control(
    front_vehicle_id, core_vehicle_id, rear_vehicle_id,
    group_vehicles=None,
    control_duration=10.0,  # 换道控制持续时间（秒）
    update_interval=0.1,    # 状态更新间隔（秒）
    print_interval=1.0,     # 日志打印间隔（秒）
    target_front_gap=TARGET_LANE_CHANGE_GAP,
    target_rear_gap=TARGET_LANE_CHANGE_GAP,
    min_safe_gap=MIN_CONTROL_SAFE_GAP,
    convergence_tolerance=2.0,
    stable_steps_required=5,
    max_control_duration=None,
    history_collector=None
):
    """
    执行正式的换道控制流程
    :param front_vehicle_id: 专用车道前车ID
    :param core_vehicle_id: 混合车道核心车辆ID
    :param rear_vehicle_id: 专用车道后车ID
    :param group_vehicles: 群组车辆列表（如果是群组）
    :param control_duration: 换道控制持续时间
    :param update_interval: 状态更新间隔
    """
    print("\n===== 开始执行换道控制流程 =====")

    if group_vehicles is None:
        group_vehicles = [core_vehicle_id]
    elif core_vehicle_id not in group_vehicles:
        group_vehicles = [core_vehicle_id] + list(group_vehicles)

    follower_group = [vehicle_id for vehicle_id in group_vehicles if vehicle_id != core_vehicle_id]
    if follower_group:
        print(f"[GROUP] 控制阶段仅控制核心车辆 {core_vehicle_id}，并将控制结果同步给群组车辆 {follower_group}")

    ensure_vehicle_in_dicts(front_vehicle_id, default_speed=30.0, default_position=200.0)
    ensure_vehicle_in_dicts(core_vehicle_id, default_speed=25.0, default_position=150.0)
    ensure_vehicle_in_dicts(rear_vehicle_id, default_speed=28.0, default_position=100.0)
    for vehicle_id in follower_group:
        ensure_vehicle_in_dicts(
            vehicle_id,
            default_speed=vehicle_speeds.get(core_vehicle_id, 25.0),
            default_position=vehicle_positions.get(core_vehicle_id, 150.0),
            default_acceleration=vehicle_accelerations.get(core_vehicle_id, 0.0)
        )

    vehicle_accelerations[front_vehicle_id] = 0.0
    front_reference_speed = vehicle_speeds.get(front_vehicle_id, 30.0)

    if max_control_duration is None:
        max_control_duration = max(control_duration, 20.0)
    min_required_updates = max(1, int(control_duration / update_interval))
    total_updates = max(1, int(max_control_duration / update_interval))
    stable_steps = 0
    elapsed_time = 0.0
    next_print_time = 0.0

    for i in range(total_updates):
        front_pos = vehicle_positions.get(front_vehicle_id, 200.0)
        core_pos = vehicle_positions.get(core_vehicle_id, 150.0)
        rear_pos = vehicle_positions.get(rear_vehicle_id, 100.0)

        s1 = front_pos - core_pos
        s2 = core_pos - rear_pos
        if front_pos <= core_pos or core_pos <= rear_pos:
            print(f"[ERROR] 初始位置顺序错误：front={front_pos:.2f}, core={core_pos:.2f}, rear={rear_pos:.2f}")
            return False

        control_result = calculate_lane_change_control(
            s1, s2,
            front_vehicle_id, core_vehicle_id, rear_vehicle_id,
            dt=update_interval,
            target_gap_front=target_front_gap,
            target_gap_rear=target_rear_gap,
            min_safe_gap=min_safe_gap
        )

        a2 = control_result["a2"]
        a3 = control_result["a3"]

        vehicle_accelerations[core_vehicle_id] = a2
        vehicle_accelerations[rear_vehicle_id] = a3
        vehicle_accelerations[front_vehicle_id] = 0.0

        current_v2 = vehicle_speeds.get(core_vehicle_id, 25.0)
        new_v2 = current_v2 + a2 * update_interval
        new_v2 = max(MIN_SPEED_MIXED, min(MAX_SPEED_MIXED, new_v2))
        vehicle_speeds[core_vehicle_id] = new_v2
        for vehicle_id in follower_group:
            vehicle_speeds[vehicle_id] = new_v2
            vehicle_accelerations[vehicle_id] = a2

        current_v3 = vehicle_speeds.get(rear_vehicle_id, 28.0)
        new_v3 = current_v3 + a3 * update_interval
        new_v3 = max(MIN_SPEED, min(MAX_SPEED, new_v3))
        vehicle_speeds[rear_vehicle_id] = new_v3
        vehicle_speeds[front_vehicle_id] = front_reference_speed

        vehicles_to_update = [front_vehicle_id, core_vehicle_id, rear_vehicle_id] + follower_group
        update_multiple_vehicles_positions(vehicles_to_update, update_interval)

        front_pos_updated = vehicle_positions.get(front_vehicle_id, 200.0)
        core_pos_updated = vehicle_positions.get(core_vehicle_id, 150.0)
        rear_pos_updated = vehicle_positions.get(rear_vehicle_id, 100.0)

        s1_updated = front_pos_updated - core_pos_updated
        s2_updated = core_pos_updated - rear_pos_updated

        if s1_updated < 0:
            print(f"[WARNING] 位置关系异常：核心车辆位置({core_pos_updated:.2f}m) > 前车位置({front_pos_updated:.2f}m)")
        if s2_updated < 0:
            print(f"[WARNING] 位置关系异常：后车位置({rear_pos_updated:.2f}m) > 核心车辆位置({core_pos_updated:.2f}m)")

        gap_error_front = s1_updated - target_front_gap
        gap_error_rear = s2_updated - target_rear_gap
        if abs(gap_error_front) <= convergence_tolerance and abs(gap_error_rear) <= convergence_tolerance:
            stable_steps += 1
        else:
            stable_steps = 0

        should_print = elapsed_time + update_interval >= next_print_time - 1e-9
        if should_print:
            log_time = elapsed_time + update_interval
            print(f"\n--- 换道控制状态 t={log_time:.2f}s ({i+1}/{total_updates}) ---")
            print(f"[STATUS] 前车 {front_vehicle_id}: 速度={front_reference_speed:.2f} m/s, 加速度=0.00 m/s^2, 位置={front_pos_updated:.2f} m")
            print(f"[STATUS] 核心车控制结果 {core_vehicle_id}: 速度={new_v2:.2f} m/s, 加速度={a2:.2f} m/s^2, 位置={core_pos_updated:.2f} m")
            print(f"[STATUS] 后车 {rear_vehicle_id}: 速度={new_v3:.2f} m/s, 加速度={a3:.2f} m/s^2, 位置={rear_pos_updated:.2f} m")
            if follower_group:
                follower_status = ", ".join(
                    f"{vehicle_id}(v={vehicle_speeds.get(vehicle_id, new_v2):.2f}, a={vehicle_accelerations.get(vehicle_id, a2):.2f}, x={vehicle_positions.get(vehicle_id, core_pos_updated):.2f})"
                    for vehicle_id in follower_group
                )
                print(f"[STATUS] 群组同步结果: {follower_status}")
            print(f"[STATUS] 间距: 前车-核心={s1_updated:.2f} m, 核心-后车={s2_updated:.2f} m")
            print(f"[STATUS] 与目标误差: e1={gap_error_front:.2f} m, e2={gap_error_rear:.2f} m")
            print(f"[STATUS] 预测下一步: s1_next={control_result['s1_next']:.2f} m, s2_next={control_result['s2_next']:.2f} m, 求解状态={control_result['status']}")
            next_print_time += max(print_interval, update_interval)

        elapsed_time += update_interval

        if history_collector is not None:
            history_collector.append({
                "time": round(elapsed_time, 6),
                "front_vehicle_id": front_vehicle_id,
                "core_vehicle_id": core_vehicle_id,
                "rear_vehicle_id": rear_vehicle_id,
                "follower_group": follower_group.copy(),
                "front_speed": front_reference_speed,
                "front_acceleration": 0.0,
                "front_position": front_pos_updated,
                "core_speed": new_v2,
                "core_acceleration": a2,
                "core_position": core_pos_updated,
                "rear_speed": new_v3,
                "rear_acceleration": a3,
                "rear_position": rear_pos_updated,
                "s1": s1_updated,
                "s2": s2_updated,
                "followers": {
                    vehicle_id: {
                        "speed": vehicle_speeds.get(vehicle_id, new_v2),
                        "acceleration": vehicle_accelerations.get(vehicle_id, a2),
                        "position": vehicle_positions.get(vehicle_id, core_pos_updated),
                    }
                    for vehicle_id in follower_group
                },
            })

        min_duration_reached = (i + 1) >= min_required_updates
        target_gap_reached = s1_updated >= target_front_gap and s2_updated >= target_rear_gap
        safe_gap_reached = s1_updated >= min_safe_gap and s2_updated >= min_safe_gap
        if min_duration_reached and safe_gap_reached and (stable_steps >= stable_steps_required or target_gap_reached):
            if not should_print:
                print(f"\n--- 换道控制状态 t={elapsed_time:.2f}s ({i+1}/{total_updates}) ---")
                print(f"[STATUS] 前车 {front_vehicle_id}: 速度={front_reference_speed:.2f} m/s, 加速度=0.00 m/s^2, 位置={front_pos_updated:.2f} m")
                print(f"[STATUS] 核心车控制结果 {core_vehicle_id}: 速度={new_v2:.2f} m/s, 加速度={a2:.2f} m/s^2, 位置={core_pos_updated:.2f} m")
                print(f"[STATUS] 后车 {rear_vehicle_id}: 速度={new_v3:.2f} m/s, 加速度={a3:.2f} m/s^2, 位置={rear_pos_updated:.2f} m")
                if follower_group:
                    follower_status = ", ".join(
                        f"{vehicle_id}(v={vehicle_speeds.get(vehicle_id, new_v2):.2f}, a={vehicle_accelerations.get(vehicle_id, a2):.2f}, x={vehicle_positions.get(vehicle_id, core_pos_updated):.2f})"
                        for vehicle_id in follower_group
                    )
                    print(f"[STATUS] 群组同步结果: {follower_status}")
                print(f"[STATUS] 间距: 前车-核心={s1_updated:.2f} m, 核心-后车={s2_updated:.2f} m")
                print(f"[STATUS] 与目标误差: e1={gap_error_front:.2f} m, e2={gap_error_rear:.2f} m")
                print(f"[STATUS] 预测下一步: s1_next={control_result['s1_next']:.2f} m, s2_next={control_result['s2_next']:.2f} m, 求解状态={control_result['status']}")
            print(f"[OK] 控制阶段满足安全/目标要求，结束换道控制")
            return True

        if min_duration_reached and not safe_gap_reached and should_print:
            print(f"[INFO] 已达到计划控制时长，但后续仍需继续调整以满足最小安全间距 {min_safe_gap:.2f} m")

        time.sleep(update_interval)

    final_front_gap = vehicle_positions.get(front_vehicle_id, 200.0) - vehicle_positions.get(core_vehicle_id, 150.0)
    final_rear_gap = vehicle_positions.get(core_vehicle_id, 150.0) - vehicle_positions.get(rear_vehicle_id, 100.0)
    if final_front_gap >= min_safe_gap and final_rear_gap >= min_safe_gap:
        print("\n===== 换道控制流程完成（达到安全距离） =====")
        return True

    print("\n===== 换道控制流程结束（未达到安全距离要求） =====")
    print(f"[FAIL] 最终间距不足：前车-核心={final_front_gap:.2f} m, 核心-后车={final_rear_gap:.2f} m, 最小安全间距={min_safe_gap:.2f} m")
    return False






