import json
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
import requests
from std_msgs.msg import String

OLLAMA_URL = 'http://localhost:11434/api/generate'
SYSTEM = (
    '너는 로봇 시나리오 선택 명령 파서다. '
    '반드시 JSON 한 개로만 답하라. '
    '시나리오 1, A 구역, 물체 잡기, 또는 작업 시작 명령은 room1로 판단한다. '
    'C 구역, C 지점, 물체 놓기, 또는 다음 구역 이동 명령은 go_c로 판단한다. '
    '예시1: "A구역으로 가" -> {"scenario": "room1"} '
    '예시2: "C구역으로 이동해" -> {"scenario": "go_c"} '
    '명령이 불명확하면 {"scenario": null}로 답하라.'
)

ALLOWED = {'room1', 'go_c'}


def start_ollama():
    try:
        res = requests.get('http://localhost:11434/api/tags', timeout=2)
        res.raise_for_status()
        return True
    except requests.RequestException:
        pass
    try:
        subprocess.Popen(
            ['ollama', 'serve'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True
        )
    except OSError as e:
        print(f'Failed to start Ollama: {e}')
        return False
    for _ in range(20):
        try:
            res = requests.get('http://localhost:11434/api/tags', timeout=1)
            res.raise_for_status()
            return True
        except requests.RequestException:
            time.sleep(1)
    return False


class LlmCmd(Node):

    def __init__(self):
        super().__init__('llm_cmd')
        self.declare_parameter('model', 'llama3.2:3b')
        self.create_subscription(String, '/voice_cmd', self.on_cmd, 10)
        self.pub = self.create_publisher(String, '/scenario_selection', 10)
        self.get_logger().info('llm_cmd ready — Ollama가 떠 있어야 한다')

    def on_cmd(self, msg):
        text = msg.data.strip()
        payload = {
            'model': self.get_parameter('model').value,
            'prompt': SYSTEM + '\n명령: ' + text,
            'format': 'json',
            'stream': False,
            'keep_alive': '30m',
            'options': {'temperature': 0.0},
        }
        scenario = None
        try:
            res = requests.post(OLLAMA_URL, json=payload, timeout=30)
            res.raise_for_status()
            plan = json.loads(res.json()['response'])
            if isinstance(plan, dict):
                raw = plan.get('scenario')
                if isinstance(raw, str):
                    s = raw.strip().lower()
                    if s in ('go_c', 'c', 'c구역', 'c_zone', 'room_c', 'place'):
                        scenario = 'go_c'
                    elif s in ('room1', 'a', 'a구역', 'a_zone', 'pick', 'scenario1'):
                        scenario = 'room1'
        except Exception as e:
            print(f'[LLM 오류] {e}')

        if scenario not in ALLOWED:
            low = text.lower()
            if any(k in low for k in ('c', '놓', '다음')):
                scenario = 'go_c'
            elif any(k in low for k in ('a', 'room1', '1', '시작', '잡')):
                scenario = 'room1'

        if scenario not in ALLOWED:
            print(f'[인식 실패] 다시 입력해 주세요: "{text}"')
            return

        deadline = time.monotonic() + 10.0
        while rclpy.ok() and self.pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                print('[오류] core 노드가 연결되지 않았습니다.')
                return
            time.sleep(0.1)

        if not rclpy.ok():
            return

        self.pub.publish(String(data=scenario))
        print(f'[전송 완료] "{text}" -> {scenario}')

    def terminal_input(self):
        print('\n=== Robot LLM Terminal ===')
        print('Type your command and press Enter. (예: A구역으로 가 / C구역으로 이동해)')
        while rclpy.ok():
            try:
                command = input('Robot > ').strip()
                if command:
                    self.on_cmd(String(data=command))
            except (EOFError, KeyboardInterrupt):
                break


def main():
    if not start_ollama():
        print('ollama 연결실패')
        return
    rclpy.init()
    node = LlmCmd()
    input_thread = threading.Thread(target=node.terminal_input, daemon=True)
    input_thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()