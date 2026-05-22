#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AI 自动平衡小车调参中间件 (智谱 GLM 终极防呆版)
包含：Python预计算波形、强制纯JSON输出、串口断线重发、GBK解码、AI算式拦截过滤
"""

import serial
import serial.tools.list_ports
import threading
import sys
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

# 当前基础 PID（如果你正在单调直立环，请确保 Speed 设为 0.0）
current_pids = {
    "Balance_Kp": 1.0, 
    "Balance_Kd": 0.07, 
    "Speed_Kp": 0.0, 
    "Speed_Ki": 0.0
}

# 物理安全限幅
LIMITS = {
    "Balance_Kp_max": 2.0,  "Balance_Kp_min": 0.0,
    "Balance_Kd_max": 0.5,  "Balance_Kd_min": 0.0,
    "Speed_Kp_max": 5.0,    "Speed_Kp_min": 0.0,
    "Speed_Ki_max": 0.1,    "Speed_Ki_min": 0.0,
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
    """独立的 AI 请求线程，包含 Python 预计算机制与防幻觉清洗"""
    print("\n[AI 诊断中] 正在分析过去 3 秒的姿态波形，请稍候...")
    app_state['is_ai_thinking'] = True
    
    # ---------------- 数据预处理 ----------------
    lines = csv_data.strip().split('\n')
    rolls = []
    for line in lines:
        parts = line.split(',')
        if len(parts) >= 3:
            try:
                rolls.append(float(parts[2])) # 提取 Roll 角度 (第3列)
            except:
                pass
                
    if rolls:
        roll_max = max(rolls)
        roll_min = min(rolls)
        roll_fluctuation = roll_max - roll_min
    else:
        roll_max, roll_min, roll_fluctuation = 0, 0, 0
        
    print(f"[数据统计] 当前 Roll 波动范围: {roll_fluctuation:.2f} 度 (Max:{roll_max:.2f}, Min:{roll_min:.2f})")
    # ---------------------------------------------------------
    
    current_pid_status = f"Balance_Kp: {current_pids['Balance_Kp']}, Balance_Kd: {current_pids['Balance_Kd']}, Speed_Kp: {current_pids['Speed_Kp']}, Speed_Ki: {current_pids['Speed_Ki']}"
    
    prompt = f"""
你是一个资深的无刷电机串级 PID 调参专家。

### 1. 【核心强制事实】Python 预处理统计数据（绝对不许忽视！）
在过去的 3 秒内，小车的 Roll 角度最大值为 {roll_max:.2f} 度，最小值为 {roll_min:.2f} 度，**真实波动范围为 {roll_fluctuation:.2f} 度**。
- 如果真实波动范围 > 2.0 度，说明系统绝对没有稳定，必须继续调参！
- 仅当真实波动范围 < 1.0 度时，才允许判断为“死区，停止调整”。

### 2. 当前使用的 PID 参数与红线
{current_pid_status}
- 单次修改幅度不允许超过 ±10%！
- 绝不允许将 Balance_Kd 降到 0.02 以下！
- **如果当前的 Speed_Kp 和 Speed_Ki 为 0.0，说明用户目前已经关闭了速度环，正在单独调试直立环。你必须强制保持它们为 0.0，绝对不允许修改它们！**

### 3. 微调诊断法则
- **超过 3 度的大幅摇晃/慢摇（钟摆）**：这说明直立环太软（刚度不够），导致小车无法有效抵抗重力倾斜。策略：**增加直立环 Balance_Kp**。
- **高频打手/嗡嗡声**：弹簧太硬或阻尼过大。微降 Balance_Kp 或微降 Balance_Kd。

### 4. 任务与输出格式要求（极其严格！）
请根据 Python 提供的【真实波动范围】，判断症状并输出下一轮参数。
**【致命警告】**：你输出的 JSON 中的值必须是最终计算好的【纯浮点数字】！**绝对不允许**包含任何数学运算表达式。全篇回复只能包含一个 JSON 块！

下面是回复格式示例（注意：示例中的 9.999 只是格式占位符，你必须基于当前的实际参数 {current_pids['Balance_Kp']} 和 {current_pids['Balance_Kd']} 重新计算！不要照抄占位符！）：

分析：真实波动范围达 {roll_fluctuation:.2f} 度，属于大幅摇晃，直立环刚度不足。建议增加直立环 Kp 以提升抗倾倒能力，维持 Kd 不变。
{{
  "Balance_Kp": 9.999, 
  "Balance_Kd": 9.999, 
  "Speed_Kp": 0.0, 
  "Speed_Ki": 0.0
}}

### 5. 任务与输出格式要求（极其严格！）
请根据 Python 提供的【真实波动范围】，判断症状并输出下一轮参数。
**【致命警告】**：你输出的 JSON 中的值必须是最终计算好的【纯浮点数字】！**绝对不允许**在 JSON 中包含任何数学运算表达式（如 `0.81 * 1.1` 是非法的，必须直接输出 `0.891`）。全篇回复只能包含一个 JSON 块！

示例回复：
分析：真实波动范围达 {roll_fluctuation:.2f} 度，属于大幅摇晃，直立环刚度不足。建议增加直立环 Kp 以提升抗倾倒能力，维持 Kd 不变。
{{"Balance_Kp": 0.891, "Balance_Kd": 0.064, "Speed_Kp": 0.0, "Speed_Ki": 0.0}}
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
            
            # 【核心修复 1】：拦截并计算 JSON 中的非法数学运算式 (如 0.891 * 1.1)
            def math_replacer(match):
                try:
                    # 安全地计算简单的四则运算，并保留4位小数
                    return str(round(eval(match.group(0)), 4))
                except:
                    return match.group(0)
            
            # 将类似 "0.89 * 1.1" 替换为计算后的字符串 "0.979"
            clean_json_str = re.sub(r'([0-9.]+)\s*([\+\-\*\/])\s*([0-9.]+)', math_replacer, json_str)
            
            # 使用清理干净的字符串进行 JSON 解析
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
            
            # 【核心修复 2】：发送防碎片化与防拥堵机制
            time.sleep(0.05)            # 给单片机 50ms 喘息时间
            ser.reset_input_buffer()    # 清空输入区垃圾
            ser.reset_output_buffer()   # 清空输出区
            ser.write(cmd.encode('utf-8'))
            ser.flush()                 # 强制等待全部字节发送完毕
            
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
        print("AI 自动调参通信中间件 (智谱终极版)")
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
                print("  - 输入 'start' 开始收集数据")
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
                        print(f"\n[系统] 开始抓取遥测波形，持续 {COLLECT_DURATION} 秒...")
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