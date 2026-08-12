# ros2 service call /get_keyword std_srvs/srv/Trigger "{}"

import json
import os
import time
import rclpy
import pyaudio
from rclpy.node import Node

from ament_index_python.packages import get_package_share_directory
from dotenv import load_dotenv
from langchain_openai import ChatOpenAI
from langchain.prompts import PromptTemplate  # d2 이거를 langchain_core로 바꿈
# from langchain.chains import LLMChain

from std_srvs.srv import Trigger
from voice_processing.MicController import MicController, MicConfig

from voice_processing.wakeup_word import WakeupWord
from voice_processing.stt import STT

from .intent import extract_intent

############ Package Path & Environment Setting ############
# ditto_system는 colcon ament_python 패키지로 빌드/설치되므로
# get_package_share_directory()로 resource/를 정상적으로 찾을 수 있다.

RESOURCE_PATH = os.path.join(get_package_share_directory("ditto_system"), "resource")
ENV_PATH = os.path.join(RESOURCE_PATH, ".env")
load_dotenv(dotenv_path=ENV_PATH)
openai_api_key = os.getenv("OPENAI_API_KEY")

############ Voice Status Publishing ############
# 웹 백엔드(backend/routes/voice.py)가 폴링해서 UI에 "웨이크워드 대기중/녹음중/처리중"과
# 인식된 문장을 보여줄 수 있도록, robot_replay.py의 _publish_runtime_status()와 동일한
# 방식(임시 파일 + os.replace로 원자적 교체)으로 상태를 파일에 남긴다.
from .paths import RUNTIME_DIR
_VOICE_STATUS_PATH = os.path.join(RUNTIME_DIR, "voice_status.json")
_VOICE_STATUS_TMP_PATH = _VOICE_STATUS_PATH + ".tmp"
os.makedirs(RUNTIME_DIR, exist_ok=True)


def publish_voice_status(state, **extra):
    payload = {"state": state, "updated_at": time.time(), **extra}
    try:
        with open(_VOICE_STATUS_TMP_PATH, "w") as f:
            json.dump(payload, f, ensure_ascii=False)
        os.replace(_VOICE_STATUS_TMP_PATH, _VOICE_STATUS_PATH)
    except OSError as e:
        print(f"[음성 상태 기록 오류] {e}")

############ AI Processor ############
# class AIProcessor:
#     def __init__(self):



############ GetKeyword Node ############
class GetKeyword(Node):
    def __init__(self):


        self.llm = ChatOpenAI(
            model="gpt-4o", temperature=0.5, openai_api_key=openai_api_key
        )

        prompt_content = """
            당신은 사용자의 문장에서 특정 도구와 목적지를 추출해야 합니다.

            <목표>
            - 문장에서 다음 리스트에 포함된 도구를 최대한 정확히 추출하세요.
            - 문장에 등장하는 도구의 목적지(어디로 옮기라고 했는지)도 함께 추출하세요.

            <도구 리스트>
            - hammer(망치), screwdriver(드라이버), wrench(스패너), brush(솔), pos1, pos2, pos3

            <출력 형식>
            - 다음 형식을 반드시 따르세요: [도구1 도구2 ... / pos1 pos2 ...]
            - 도구와 위치는 각각 공백으로 구분
            - 도구가 없으면 앞쪽은 공백 없이 비우고, 목적지가 없으면 '/' 뒤는 공백 없이 비웁니다.
            - 도구와 목적지의 순서는 등장 순서를 따릅니다.
            - 도구 리스트의 한글 표기(망치/드라이버/스패너/솔)가 사용자 문장에 나오면
              반드시 대응하는 영어 이름(hammer/screwdriver/wrench/brush)으로 출력하세요.

            <특수 규칙>
            - 명확한 도구 명칭이 없지만 문맥상 유추 가능한 경우(예: "못 박는 것" → hammer,
              "먼지 터는 것"/"청소용 붓" → brush)는 리스트 내 항목으로 최대한 추론해 반환하세요.
            - 다수의 도구와 목적지가 동시에 등장할 경우 각각에 대해 정확히 매칭하여 순서대로 출력하세요.

            <예시>
            - 입력: "hammer를 pos1에 가져다 놔"  
            출력: hammer / pos1

            - 입력: "왼쪽에 있는 해머와 wrench를 pos1에 넣어줘"  
            출력: hammer wrench / pos1

            - 입력: "왼쪽에 있는 hammer를줘"  
            출력: hammer /

            - 입력: "왼쪽에 있는 못 박을 수 있는것을 줘"  
            출력: hammer /

            - 입력: "솔 가져와"
            출력: brush /

            - 입력: "스패너 가져와"
            출력: wrench /

            - 입력: "hammer는 pos2에 두고 screwdriver는 pos1에 둬"  
            출력: hammer screwdriver / pos2 pos1

            <사용자 입력>
            "{user_input}"                
        """

        self.prompt_template = PromptTemplate(
            input_variables=["user_input"], template=prompt_content
        )
        self.lang_chain = self.prompt_template | self.llm
        # self.lang_chain = LLMChain(llm=self.llm, prompt=self.prompt_template)
        self.stt = STT(openai_api_key=openai_api_key)


        super().__init__("get_keyword_node")
        # 오디오 설정
        mic_config = MicConfig(
            chunk=12000,
            rate=48000,
            channels=1,
            record_seconds=5,
            fmt=pyaudio.paInt16,
            device_index=10,
            buffer_size=24000,
        )
        self.mic_controller = MicController(config=mic_config)
        # self.ai_processor = AIProcessor()

        self.get_logger().info("MicRecorderNode initialized.")
        self.get_logger().info("wait for client's request...")
        self.get_keyword_srv = self.create_service(
            Trigger, "get_keyword", self.get_keyword
        )
        self.wakeup_word = WakeupWord(mic_config.buffer_size)

    def extract_keyword(self, output_message):  # d2 이 함수 일부 수정함
        response = self.lang_chain.invoke({"user_input": output_message})
        result = response.content

        object, target = result.strip().split("/")

        object = object.split()
        target = target.split()

        print(f"llm's response: {object}")
        print(f"object: {object}")
        print(f"target: {target}")
        return object
    
    def get_keyword(self, request, response):  # 요청과 응답 객체를 받아야 함    # d2 이 함수 일부 수정함
        try:
            print("open stream")
            self.mic_controller.open_stream()
            self.wakeup_word.set_stream(self.mic_controller.stream)
        except OSError:
            self.get_logger().error("Error: Failed to open audio stream")
            self.get_logger().error("please check your device index")
            return None

        publish_voice_status("listening_for_wakeword")
        while not self.wakeup_word.is_wakeup():
            pass

        # STT --> Keword Extract --> Embedding
        publish_voice_status("recording")
        output_message = self.stt.speech2text()

        publish_voice_status("processing", transcript=output_message)

        # [v2] Task Intent 추출: 규칙 우선 -> LLM 폴백. 결과는 JSON으로 반환한다.
        #   {"task": "bring|hammering|brushing", "tool": "hammer|brush|...",
        #    "transcript": "..."}
        # LLM이 tool만 반환하던 기존 방식과 달리 task까지 구분한다 (64항).
        intent = extract_intent(output_message, self.llm)
        if intent is not None:
            payload = {**intent, "transcript": output_message}
            self.get_logger().warn(f"Intent: {payload}")
            publish_voice_status("done", transcript=output_message, intent=intent)
            response.success = True
            response.message = json.dumps(payload, ensure_ascii=False)
            return response

        # 폴백: 레거시 도구 리스트 추출 (intent 판단 불가 시)
        keyword = self.extract_keyword(output_message)
        self.get_logger().warn(f"Detected tools (legacy): {keyword}")
        publish_voice_status("done", transcript=output_message, tools=keyword)
        response.success = bool(keyword)
        response.message = " ".join(keyword)
        return response


def main():  # d2 메인문 일부 수정
    rclpy.init()
    node = GetKeyword()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
