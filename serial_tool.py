#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AI 自动平衡小车调参中间件 (串级 PID 优化版)
包含：Python预计算波形、直立+速度双环协同诊断、强制纯JSON输出、串口防拥堵
"""

import serial
import serial.tools.list_ports
import threading
import time
import json
import re
from zhipuai import ZhipuAI

# ==================== AI 与系统配置区 ====================
TARGET_PORT = 'COM22'
BAUDRATE = 115200
TIMEOUT = 1
COLLECT_DURATION = 5.0  # 每次收集多少秒的数据发给 AI

# 【必填】请填入你的智谱 AI API KEY
API_KEY = "c0aa068d733c4785a01f8cdcb856a087.HrBDKgar1SicpVQs"
client = ZhipuAI(api_key=API_KEY)

# 当前基础 PID（串级 PID 起步参数，请根据你的小车实际情况修改初始值）
# 建议：先有一套能勉强站立的直立环参数，再加入极小的速度环参数让 AI 调
current_pids = {
    "Balance_Kp": 0.81,  
    "Balance_Kd": 0.064,  
    "Speed_Kp": 0.6,  
    "Speed_Ki": 0.003
}

# 物理安全限幅
LIMITS = {
    "Balance_Kp_max": 2.5,  "Balance_Kp_min": 0.0,
    "Balance_Kd_max": 0.5,  "Balance_Kd_min": 0.0,
    "Speed_Kp_max": 5.0,    "Speed_Kp_min": 0.0,
    "Speed_Ki_max": 0.5,    "Speed_Ki_min": 0.0,
}

# 全局状态控制字典
app_state = {
    'is_collecting': False,
    'telemetry_data': [],
    'start_time': 0,
    'is_ai_thinking': False,
    'pending_pids': None,    
    'pending_cmd': "",       
    'retry_count': 0         
}
# ========================================================

def scan_ports():
    print("\n" + "="*50)
    print("扫描可用串口...")
    print("="*50)
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("未找到任何串口设备")
        return []
    print(f"\n找到 {len(ports)} 个串口:\n")
    for i, port in enumerate(ports, 1):
        print(f"{i}. {port.device}")
        print(f"   描述: {port.description}")
    return [port.device for port in ports]

def ask_ai_for_pid(csv_data, ser):
    """独立的 AI 请求线程，处理串级 PID 双环数据"""
    print("\n[AI 诊断中] 正在分析串级 PID 遥测波形，请稍候...")
    app_state['is_ai_thinking'] = True
    
    # ---------------- 数据预处理 ----------------
    lines = csv_data.strip().split('\n')
    rolls = []
    speeds = []
    target_speeds = []
    
    for line in lines:
        parts = line.split(',')
        # 数据格式要求: Rel_Time, Target_Angle, MPU6050.Roll, MPU6050.Gx, Target_Speed, current_car_speed
        # 注意：parts[0] 是 Python 注入的时间戳 Rel_Time
        if len(parts) >= 6:
            try:
                rolls.append(float(parts[2]))         # MPU6050.Roll
                target_speeds.append(float(parts[4])) # Target_Speed
                speeds.append(float(parts[5]))        # current_car_speed
            except:
                pass
                
    if rolls and speeds:
        roll_max, roll_min = max(rolls), min(rolls)
        roll_fluctuation = roll_max - roll_min
        
        speed_avg = sum(speeds) / len(speeds)
        target_speed_avg = sum(target_speeds) / len(target_speeds)
        speed_fluctuation = max(speeds) - min(speeds)
        speed_error = target_speed_avg - speed_avg
    else:
        roll_max, roll_min, roll_fluctuation = 0, 0, 0
        speed_avg, target_speed_avg, speed_fluctuation, speed_error = 0, 0, 0, 0
        
    print(f"[姿态统计] Roll 波动: {roll_fluctuation:.2f} 度 (Max:{roll_max:.2f}, Min:{roll_min:.2f})")
    print(f"[速度统计] 目标速度: {target_speed_avg:.2f}, 实际平均: {speed_avg:.2f}, 稳态误差: {speed_error:.2f}, 波动: {speed_fluctuation:.2f}")
    # ---------------------------------------------------------
    
    current_pid_status = f"Balance_Kp: {current_pids['Balance_Kp']}, Balance_Kd: {current_pids['Balance_Kd']}, Speed_Kp: {current_pids['Speed_Kp']}, Speed_Ki: {current_pids['Speed_Ki']}"
    
    prompt = f"""
你是一个资深的无刷电机平衡小车串级 PID 调参专家。

【当前阶段核心任务】
用户的直立环（内环 PD）已经调节得非常稳定，现在的绝对核心任务是【专门攻克速度环（外环 PI）】。
速度环的输出是直立环的目标角度 (Target_Angle)。

### 1. 【核心强制事实】预处理统计数据（绝对不许忽视！）
在过去的 {COLLECT_DURATION} 秒内，小车运行状态如下：
- 【直立环状态】：Roll 角度波动范围为 {roll_fluctuation:.2f} 度 (Max:{roll_max:.2f}, Min:{roll_min:.2f})。
- 【速度环状态】：目标车速为 {target_speed_avg:.2f}，实际平均车速为 {speed_avg:.2f}。速度稳态误差为 {speed_error:.2f}，速度波动范围为 {speed_fluctuation:.2f}。

### 2. 当前使用的 PID 参数与修改红线
{current_pid_status}
- **【锁定直立环】**：除非 Roll 波动大于 2.5 度，否则【绝对不允许】大幅修改 Balance_Kp 和 Balance_Kd。
- **【主放速度环】**：调参重心必须放在 Speed_Kp 和 Speed_Ki 上，单次修改幅度允许在 ±5% 到 ±15% 之间。

### 3. 速度环（外环 PI）微调诊断法则（极其重要！）
- **情况 A（速度环太软，需增加 Speed_Kp）**：如果实际速度明显跟不上目标速度（存在稳态误差），且 Roll 角度波动很小（< 2.0度），说明车很稳但“动力偏肉”、外环 P 不足。策略：**增加 Speed_Kp**，微增 Speed_Ki。
- **情况 B（速度环太硬，需降低 Speed_Kp）**：低频慢摇（像钟摆一样前后长周期摆动，Roll 波动 > 2.5度）或加减速时车身剧烈摇晃。这是速度环给了内环过大的目标角度补偿。策略：**显著降低 Speed_Kp**。
- **情况 C（仅需补积分，增加 Speed_Ki）**：速度波动很小（< 1.0），Roll 波动也很小，但就是存在恒定的速度静差。策略：仅**增加 Speed_Ki**，保持 Speed_Kp 不变。
- **情况 D（完美收敛，禁止修改）**：如果 速度误差绝对值 < 0.1 且 速度波动 < 1.0 且 Roll波动 < 2.0。说明参数极佳！**禁止继续调整**，直接原样输出当前参数。

### 4. 任务与输出格式要求（极其严格！）
请根据【真实数据】判断属于上述哪种情况，并输出下一轮的 4 个参数。
**【致命警告】**：你输出的 JSON 中的值必须是计算好的【纯浮点数字】！绝对不允许包含任何数学运算表达式。全篇回复只能包含一个 JSON 块！

示例回复：
分析：直立环存在轻微高频抖动，且带有低频慢摇。这说明 Balance_Kp 稍大，且 Speed_Kp 偏强。此外存在稳态速度误差，需要增加少量 Speed_Ki。建议：微降 Balance_Kp，降低 Speed_Kp，增加 Speed_Ki。
{{
  "Balance_Kp": 0.782, 
  "Balance_Kd": 0.05, 
  "Speed_Kp": 0.085, 
  "Speed_Ki": 0.006
}}
"""
    try:
        response = client.chat.completions.create(
            model="glm-4-flash",  
            messages=[
                {"role": "user", "content": prompt}
            ],
            temperature=0.1,  
        )
        
        ai_text = response.choices[0].message.content
        print(f"\n[AI 回复]\n{ai_text}\n")
        
        json_match = re.search(r'\{.*\}', ai_text, re.DOTALL)
        if json_match:
            json_str = json_match.group(0)
            
            # 清洗非法数学运算表达式
            def math_replacer(match):
                try:
                    return str(round(eval(match.group(0)), 4))
                except:
                    return match.group(0)
            
            clean_json_str = re.sub(r'([0-9.]+)\s*([\+\-\*\/])\s*([0-9.]+)', math_replacer, json_str)
            pid_json = json.loads(clean_json_str)
            
            b_kp = float(pid_json.get("Balance_Kp", current_pids["Balance_Kp"]))
            b_kd = float(pid_json.get("Balance_Kd", current_pids["Balance_Kd"]))
            s_kp = float(pid_json.get("Speed_Kp", current_pids["Speed_Kp"]))
            s_ki = float(pid_json.get("Speed_Ki", current_pids["Speed_Ki"]))
            
            b_kp = max(LIMITS["Balance_Kp_min"], min(b_kp, LIMITS["Balance_Kp_max"]))
            b_kd = max(LIMITS["Balance_Kd_min"], min(b_kd, LIMITS["Balance_Kd_max"]))
            s_kp = max(LIMITS["Speed_Kp_min"], min(s_kp, LIMITS["Speed_Kp_max"]))
            s_ki = max(LIMITS["Speed_Ki_min"], min(s_ki, LIMITS["Speed_Ki_max"]))
            
            app_state['pending_pids'] = {
                "Balance_Kp": b_kp,
                "Balance_Kd": b_kd,
                "Speed_Kp": s_kp,
                "Speed_Ki": s_ki
            }
            
            cmd = f"{b_kp:.4f},{b_kd:.4f},{s_kp:.4f},{s_ki:.4f}\r\n"
            app_state['pending_cmd'] = cmd
            app_state['retry_count'] = 0 
            
            # 发送机制
            time.sleep(0.05)            
            ser.reset_input_buffer()    
            ser.reset_output_buffer()   
            ser.write(cmd.encode('utf-8'))
            ser.flush()                 
            
            print(f"[等待单片机确认] -> 已下发: {cmd.strip()}")
            
        else:
            print("[解析失败] AI 未返回标准 JSON 格式")
            
    except json.JSONDecodeError as e:
        print(f"\n[解析异常] JSON 格式错误或包含无法处理的非法字符: {e}")
    except Exception as e:
        print(f"\n[AI 请求异常]: {e}")
    finally:
        app_state['is_ai_thinking'] = False
        app_state['is_collecting'] = False

def read_from_serial(ser, running):
    buffer = ""
    while running['status']:
        try:
            if ser.in_waiting > 0:
                data = ser.read(ser.in_waiting)
                if data:
                    try:
                        text = data.decode('gbk', errors='ignore')
                        buffer += text
                        while '\n' in buffer:
                            line, buffer = buffer.split('\n', 1)
                            line = line.strip()
                            if not line:
                                continue
                            
                            if line.startswith('{sys}'):
                                if app_state['is_collecting'] and not app_state['is_ai_thinking']:
                                    current_time = time.time()
                                    rel_time = current_time - app_state['start_time']
                                    data_content = line.replace('{sys}', '')
                                    # 此时拼接格式: Rel_Time, Target_Angle, MPU6050.Roll, MPU6050.Gx, Target_Speed, current_car_speed
                                    app_state['telemetry_data'].append(f"{rel_time:.2f},{data_content}")
                                    
                                    if len(app_state['telemetry_data']) % 10 == 0:
                                        print(f"[收集数据] 已进行 {rel_time:.1f}/{COLLECT_DURATION} 秒...", end='\r')
                                    
                                    if rel_time >= COLLECT_DURATION:
                                        csv_data = "\n".join(app_state['telemetry_data'])
                                        threading.Thread(target=ask_ai_for_pid, args=(csv_data, ser), daemon=True).start()
                                        app_state['telemetry_data'] = []
                                        
                            elif "解析成功" in line:
                                if app_state['pending_pids']:
                                    current_pids.update(app_state['pending_pids'])
                                    app_state['pending_pids'] = None
                                    app_state['pending_cmd'] = ""
                                print(f"\n[系统同步完成] MCU 回复: {line}", flush=True)
                                
                            elif "解析失败" in line:
                                print(f"\n[MCU 报错] {line}", flush=True)
                                if app_state['pending_cmd'] and app_state['retry_count'] < 3:
                                    app_state['retry_count'] += 1
                                    print(f"[系统自动恢复] 正在进行第 {app_state['retry_count']} 次重发...")
                                    time.sleep(0.1)
                                    ser.write(app_state['pending_cmd'].encode('utf-8'))
                                elif app_state['pending_cmd']:
                                    print(f"[系统警告] 多次重发失败！已放弃本次参数更新，维持原基准。")
                                    app_state['pending_pids'] = None
                                    app_state['pending_cmd'] = ""
                            else:
                                print(f"[MCU] {line}", flush=True)
                    except Exception as e:
                        print(f"\n[解码异常]: {e}")
        except serial.SerialException as e:
            print(f"\n[错误] 串口读取异常: {e}")
            break
        except Exception as e:
            print(f"\n[错误] 读取错误: {e}")
            break
        time.sleep(0.01)

def main():
    try:
        print("="*50)
        print("AI 自动调参通信中间件 (串级 PID 双环协同版)")
        print("="*50)
        available_ports = scan_ports()
        target_port = TARGET_PORT
        baudrate = BAUDRATE
        timeout = TIMEOUT

        if target_port not in available_ports:
            print(f"\n[警告] 指定的串口 {target_port} 未找到")
            if not available_ports:
                return

        print(f"\n正在连接串口: {target_port}")
        print("-"*50)
        try:
            ser = serial.Serial(port=target_port, baudrate=baudrate, timeout=timeout)
            time.sleep(0.5)
            if ser.is_open:
                print(f"[OK] 成功连接到 {target_port}")
                print("\n使用说明:")
                print("  - 输入 'start' 开始收集双环数据")
                print("  - 输入 'quit' 退出程序")
                print("-"*50 + "\n")
            else:
                return
        except Exception as e:
            print(f"\n[错误] 连接失败: {e}")
            return

        running = {'status': True}
        read_thread = threading.Thread(target=read_from_serial, args=(ser, running), daemon=True)
        read_thread.start()

        while True:
            try:
                user_input = input().strip()
                if user_input.lower() in ['quit', 'exit']:
                    break
                elif user_input.lower() == 'start':
                    if not app_state['is_ai_thinking']:
                        print(f"\n[系统] 开始抓取双环遥测波形，持续 {COLLECT_DURATION} 秒...")
                        app_state['telemetry_data'] = []
                        app_state['start_time'] = time.time()
                        app_state['is_collecting'] = True
                    else:
                        print("\n[系统] AI 正在思考中，请稍后...")
                elif user_input.lower() == 'stop':
                    app_state['is_collecting'] = False
                    print("\n[系统] 已中止数据抓取。")
                elif user_input:
                    ser.write((user_input + '\n').encode('utf-8'))
            except KeyboardInterrupt:
                break

        running['status'] = False
        if ser.is_open:
            ser.close()

    except Exception as e:
        print(f"\n[错误] 程序运行出错: {e}")
    finally:
        print("\n" + "="*50)
        input("按 Enter 键退出...")

if __name__ == "__main__":
    main()