# 미니 스마트팩토리 음성 명령 모듈

음성 또는 텍스트로 빨강·파랑 블록 한 개의 분류를 요청하고 모의 관제 서버의 접수 결과를 확인한다. 이 PC에서는 설치와 빌드를 마쳤으므로 **아래 PyQt 창 또는 3절의 터미널 방식 중 하나를 선택**하면 된다. 실행 중인 노드는 Ctrl+C로 종료한다.

- Task 2.3에서 `voice_stt`가 마이크 또는 WAV를 WebRTC VAD로 나눠 faster-whisper로 한국어 전사를 생성한다.
- Task 2.4에서 `voice_trigger`가 로컬 Ollama의 Qwen 구조화 출력 또는 모의 파서 결과을 검증한 뒤 `submit_sort_job`만 호출한다. `voice_text`는 STT 없이 동일한 토픽으로 입력한다.
- D435i 위치 추정, Dobot·컨베이어·SO-ARM·TurtleBot3 제어와 공정 순서는 관제 및 장비 담당 범위다. 이 모듈에는 실장비 호출 경로가 없다.

## PyQt 창으로 확인하기

![모의 명령 4건을 입력한 모니터 화면](docs/monitor.png)

**한 번에 실행**하려면 기존 voice.launch.py와 voice_stt를 각 터미널에서 Ctrl+C로 종료한다. 모니터 창도 열려 있으면 닫는다. 아래 명령은 마이크, Whisper, Qwen3.5, Mock Server와 모니터를 한꺼번에 실행한다. 창을 닫으면 이 명령으로 시작한 노드가 모두 종료된다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 launch factory_voice monitor.launch.py
```

**창만 추가**하려면 기존 노드를 유지하고 새 터미널에서 다음 명령을 실행한다. 창만 닫아도 기존 노드는 계속 실행된다. 업데이트 전에 시작한 노드는 마이크 레벨, 보정 문장, 모의 서버 수신 기록을 발행하지 않으므로 전체 기능은 재시작 이후에 사용할 수 있다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 run factory_voice voice_monitor
```

1. 마이크 준비 후 “파랑 블록 하나 분류해 줘”라고 말한다. 입력 막대는 마이크 신호의 크기(dBFS)이며 음성 인식 정확도와는 관계가 없다.
2. 왼쪽에서 음성 인식 원문과 보정 문장을 비교한다. 오른쪽에서 파랑 블록 1개, 서버 수신 BLUE 1회, 접수 완료를 확인한다. 화면 추정이나 수신 기록 없음은 서버가 해당 인자를 받았다는 증거로 사용할 수 없다.
3. “파랑 블록 분류해 줘”라고 하면 수량을 다시 묻고 해당 ID로 서버를 호출하지 않는다. 최근 요청을 클릭하면 상세 화면이 고정된다. 다시 실시간으로 보려면 ‘최신 요청 보기’를 누른다.

창은 실행 이후의 최근 100건을 메모리에 보관한다. 마이크와 WAV, 텍스트 입력은 같은 전사 토픽을 사용한다. 추가로 /voice/level_dbfs(Float32), /voice/normalized 및 /mock/factory/receipts(String JSON)를 구독한다. 서버 수신과 접수 응답은 별도로 표시한다. 화면 예시는 모의 파서와 테스트 입력으로 생성했다.

## 1. 새 PC에서 의존성 설치

Ubuntu 22.04 amd64, ROS 2 Humble, 시스템 Python 3.10, Bash 기준이다. 두 패키지를 같은 워크스페이스의 src에 놓는다. 이 PC에서는 PortAudio를 사용자 경로에 풀어 썼다. 신규 설치에서는 아래처럼 시스템 라이브러리를 설치해도 된다.

```bash
cd ~/ssafy_ws
sudo apt update
sudo apt install -y python3-pyqt5 python3-pip python3-pytest python3-colcon-common-extensions libportaudio2 ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime ros-humble-rclpy ros-humble-std-msgs ros-humble-ros2launch
source src/factory_voice/env.bash
/usr/bin/python3 -m pip install --target "$FACTORY_DEPS/python" -r src/factory_voice/requirements.txt
```

음성 의존성은 ~/.local/share/factory_voice/python에 둔다. 기존 Python 패키지와 충돌하지 않도록 env.bash가 현재 셸에서만 사용자 site-packages를 제외한다. Conda가 활성화된 경우 비활성화하고 실행한다. 모든 모드에서 API 키 없이 실행한다. 모델 다운로드에는 인터넷이 필요하다.

새 PC에서는 [Ollama](https://ollama.com/download/linux)를 설치한 후 다음을 실행한다. 이 PC는 Ollama가 설치되어 있다.

```bash
ollama --version
ollama list
ollama pull qwen3.5:35b
```

서버에 연결할 수 없으면 별도 터미널에서 `ollama serve`를 실행한 뒤 다시 시도한다. 서비스가 이미 실행 중이면 추가 실행할 필요가 없다.

## 2. 빌드와 자동 테스트

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
colcon build --packages-select factory_interfaces factory_voice --symlink-install
source install/local_setup.bash
ros2 interface show factory_interfaces/srv/SubmitSortJob
python3 -m pytest -q src/factory_voice/test/test_logic.py
python3 -m pytest -q src/factory_voice/test
colcon test --packages-select factory_interfaces factory_voice
colcon test-result --verbose --test-result-base build/factory_voice
```

현재 66건이다. 순수 로직은 스키마, 부정·취소, 잘못된 타입, 큐 누락, 발화 경계, 무음 WAV 등을 확인한다. ROS 통합 테스트는 별도 도메인 88에서 직접 서버와 클라이언트를 띄워 요청 인자·횟수, 중복, BUSY, 거절, 지연, 미연결을 검증한다. Ollama 응답은 대역으로 검사한다. 실제 모델 평가는 5절을 참조한다. 결과 조회 범위는 다른 실습 패키지의 과거 기록이 섞이지 않도록 한정했다.

## 3. 터미널별 로컬 모델 시연

env.bash는 이 PC 내부 통신만 사용하고 ROS_DOMAIN_ID를 87로 맞춘다. 터미널마다 아래 준비 명령을 실행한다. 서버와 트리거는 각 한 개만 실행한다. 기존 launch가 실행 중이면 해당 터미널에서 Ctrl+C로 종료한 후 새로 시작한다. 특히 이전 버전의 mock 노드는 코드를 변경해도 재시작 전에는 그대로 동작한다. 같은 이름의 트리거 구독자가 여러 개 감지되면 새 버전은 서비스 전송을 차단한다. 실행 후 다른 터미널에서 `ros2 param get /voice_trigger llm`으로 ollama인지 확인한다.

### 터미널 1 — Mock Server와 로컬 Qwen3.5 35B

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 launch factory_voice voice.launch.py
```

모델은 첫 명령 때 로드된다. 이 PC에서 최초 실행 시 약 83초가 걸렸다. 시연 직전에 5절의 평가 명령으로 모델을 미리 불러올 수 있다. 모델 로드와 추론 중에는 추가 요청이 BUSY가 되므로 첫 응답까지 기다린다.

### 터미널 2 — 상태 구독

입력을 보내기 전에 구독을 시작한다. 이 토픽은 이전 메시지를 재생하지 않는다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 topic echo /voice/status std_msgs/msg/String --field data
```

### 터미널 3 — 텍스트 입력

아래 명령을 **한 줄씩** 실행한다. voice_text는 발행 직후 종료하므로 다음 명령은 터미널 2에 이전 요청의 결과가 표시된 뒤 보낸다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 run factory_voice voice_text '빨간 블록 하나 분류해 줘'
ros2 run factory_voice voice_text '블루 블록 한 개 분류 시작해'
ros2 run factory_voice voice_text '빨간 블록 분류해 줘'
ros2 run factory_voice voice_text '빨간 블록 하나 분류하지 마'
```

앞의 두 요청만 터미널 1에 각각 RED, BLUE와 함께 `quantity=1 calls=1`로 찍힌다. 상태는 순서대로 ACCEPTED, ACCEPTED, CLARIFY, REJECTED다. 터미널 3의 utterance_id와 서버의 id, 상태의 request_id가 같아야 한다.

같은 ID를 두 번 보내면 서버 호출은 총 한 번이고 두 번째 상태는 DUPLICATE다. 이력은 프로세스를 종료하면 사라진다.

```bash
id=$(python3 -c 'import uuid; print(uuid.uuid4())')
ros2 run factory_voice voice_text '빨간 블록 하나 분류해 줘' --id "$id"
ros2 run factory_voice voice_text '빨간 블록 하나 분류해 줘' --id "$id"
```

## 4. 터미널 3 — WAV 재현 또는 마이크

터미널 1과 2를 유지한다. 아래 WAV는 Supertonic 3 F1으로 합성한 한국어 예제다. 처음 실행할 때 Whisper small을 내려받으며 이후에는 캐시를 사용한다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 run factory_voice voice_stt --ros-args -p mode:=wav -p wav_path:="$PWD/src/factory_voice/samples/red_one.wav"
```

이 PC에서 확인한 전사문은 “빨간 블록 하나 분류해줘”다. RED 한 건이 접수되면 성공이다. 다른 파일은 16 kHz 모노 16비트 PCM WAV 절대 경로를 지정한다. 모델을 이미 받은 상태에서 네트워크 없이 실행하려면 같은 터미널에서 `export HF_HUB_OFFLINE=1`을 설정한다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
python3 -m sounddevice
ros2 run factory_voice voice_stt --ros-args -p mode:=mic
```

“마이크 준비 완료” 이후 한 문장을 말하고 600 ms 이상 쉰다. 기본 장치가 맞지 않으면 Ctrl+C 후 장치 목록의 입력 번호로 아래 13을 교체한다.

```bash
ros2 run factory_voice voice_stt --ros-args -p mode:=mic -p device:=13
```

35B와 함께 사용할 때는 Whisper를 기본 CPU int8로 두는 것이 좋다. CUDA와 호환 라이브러리가 준비된 경우 `-p compute:=cuda`를 붙여 float16을 사용한다. 모델은 프로세스당 한 번 로드한다. STT 기본값을 YAML에서 읽으려면 `--ros-args` 뒤에 `--params-file src/factory_voice/config/voice.yaml`을 추가한다.

20 ms 프레임으로 앞 200 ms를 보존하고 유성 구간 300 ms 미만, 10초 초과, 입력 누락, 빈 결과를 폐기한다. WAV가 끝나면 남은 유효 발화도 처리한다. 원본 마이크 음성은 저장하지 않는다. 전사문은 토픽과 로그에 표시된다.

### 발음이 비슷한 단어와 반복 인식

Whisper에 블록·분류·취소 관련 단어를 힌트로 준다. 터미널 3과 /voice/transcript에는 원문이 유지된다. 터미널 1의 `발화 보정` 로그에서 바뀐 문장을 확인한다. 변경된 코드를 적용할 때는 터미널 1과 마이크 노드를 모두 Ctrl+C로 종료한 후 다시 실행한다.

| 인식된 문장 | 처리 |
|---|---|
| 바람 블록 하나 옮겨줘 | 파랑 블록 하나 분류해 줘로 보정해 BLUE 한 건 요청 |
| 파랑 분류록 하나 분유해줘 | 파랑 블록 하나 분류해 줘로 보정하고 Qwen과 코드가 모두 동의하면 BLUE 한 건 접수 |
| 파랑 블록 분류해줘 분류해줘 | 반복을 정리하고 수량을 다시 질문 |
| 파랑 블록 하나 분류하지 마 | 실행 거부 |

블록 명령 문장 안에서만 ‘바람·바랑·파람’을 파랑으로 보정한다. 목적지 없는 ‘옮겨 줘’는 이 모의 공정의 분류 요청으로 처리한다. 방향이나 위치를 지정한 이동은 지원하지 않는다. 수량이나 색상을 추측하지 않는다. 누락된 항목이 명확하면 모델을 기다리지 않고 CLARIFY를 보낸다. 다시 말할 때는 색상과 수량을 포함한 문장 전체를 말한다.

## 5. 로컬 모델 확인과 변경

실행 중인 모델의 CPU·GPU 분배는 명령을 한 번 보낸 뒤 `ollama ps`로 확인한다. Qwen은 이 컴퓨터의 127.0.0.1:11434에만 연결한다. 추론 과정 출력은 끄고 2,048 토큰 문맥과 JSON 스키마를 사용한다. 모델은 마지막 사용 후 10분간 유지하도록 요청한다. 작업을 마치고 메모리를 바로 반환하려면 다른 사용자가 해당 모델을 쓰지 않는지 확인한 뒤 `ollama stop qwen3.5:35b`를 실행한다. 연결 실패 시 ERROR를 기록하고 모의 파서로 자동 전환하지 않는다.

다음 명령은 ROS 서비스 호출 없이 실제 Qwen으로 정상·누락·거절 명령 12개를 평가한다. 첫 응답에는 모델 로드가 포함될 수 있다. 다른 입력과 동시에 평가하면 지연 측정에 영향을 준다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
python3 src/factory_voice/scripts/check_qwen.py
ollama ps
```

다른 모델을 사용하려면 터미널 1의 launch를 Ctrl+C로 종료하고 아래에서 원하는 태그를 지정한다. 9B는 메모리 사용량을 줄이기 위한 선택지다. Qwen3와 Qwen2.5도 각각 `qwen3:8b`, `qwen2.5:7b`처럼 지정할 수 있다. 모델별로 평가 스크립트를 다시 실행한다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
MODEL=qwen3.5:9b
ollama pull "$MODEL"
python3 src/factory_voice/scripts/check_qwen.py --model "$MODEL"
ros2 launch factory_voice voice.launch.py model:="$MODEL"
```

launch의 기본 모델을 환경변수로 바꾸려면 .env.example의 FACTORY_QWEN_MODEL 값을 수정한 뒤 해당 파일을 source한다. 모델 없이 동작만 점검할 때는 아래 명령으로 터미널 1을 대체한다.

```bash
ros2 launch factory_voice voice.launch.py llm:=mock
```

## 6. 거절·응답 지연·미연결 직접 재현

터미널 1의 launch를 중지하고 트리거만 시작한다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 run factory_voice voice_trigger --ros-args -p llm:=mock
```

터미널 3에서 정상 명령을 보내면 서버 탐색 2초 후 UNAVAILABLE이다. 다음으로 터미널 4에서 거절 서버를 실행하고 같은 문장을 새 ID로 보낸다.

```bash
cd ~/ssafy_ws
source src/factory_voice/env.bash
ros2 run factory_voice mock_server --ros-args -p accept:=false
```

REJECTED와 서버 수신 한 건을 확인한다. 터미널 4에서 Ctrl+C 후 지연 서버로 바꾼다.

```bash
ros2 run factory_voice mock_server --ros-args -p delay_sec:=7.0
```

터미널 3에서 정상 명령을 보내고 5초 안에 다른 ID로 한 번 더 보낸다. 두 번째는 BUSY로 폐기되고 첫 요청은 5초 후 UNKNOWN이다. 늦은 응답을 받아도 자동 재전송하지 않는다. UNKNOWN이면 관제 측에서 원래 ID의 접수 여부를 먼저 확인한다.

## 7. 인터페이스와 인계 사항

| 항목 | 현재 개발 계약 |
|---|---|
| /voice/transcript | std_msgs/msg/String JSON, utterance_id는 소문자 표준 UUID, text는 전사문 |
| /voice/status | std_msgs/msg/String JSON, request_id, stage, status, reason, elapsed_ms |
| /mock/factory/submit_sort_job | factory_interfaces/srv/SubmitSortJob, request_id는 발화 ID 그대로, color는 RED 또는 BLUE, quantity는 정수 1 |
| 응답 | accepted와 message. ACCEPTED는 요청 접수만 의미하며 공정 완료 여부는 별도 확인 필요 |
| /factory/submit_sort_job | 실서버 제안 경로. 계약 미확정으로 호출 및 경로 변경 차단 |

elapsed_ms는 트리거가 전사문을 받은 시점부터 측정한다. 모델이 실행을 제안해도 허용한 한국어 단일 명령 형태와 일치해야 한다. 어순이나 표현이 달라지면 안전을 위해 거절될 수 있다. 색상·수량 누락이나 복수 색상은 재질문하고 미지원 색·수량, 장비 제어, 취소는 거절한다. 모델 오류나 계약 위반은 ERROR다.

김태수 담당자와 요청 방식·경로, 색상과 수량 범위, 생략 시 재질문, 접수 후 상태 조회, 중복 ID 보존 기간과 서버 측 중복 방지를 합의해야 한다. 이후 필드 의미를 모두 대응시킬 수 있을 때만 명시적인 실서버 모드를 추가한다.
