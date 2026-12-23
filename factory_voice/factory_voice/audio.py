import audioop
import math
import queue
from time import monotonic
import threading
import wave
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

from .nodes import transcript

RATE, FRAME = 16000, 320


class Segmenter:
    """20 ms frames. A discontinuity invalidates everything up to the next pause."""
    def __init__(self):
        self.before = deque(maxlen=10)
        self.reset()

    def reset(self, discard=False):
        self.before.clear()
        self.frames = []
        self.voiced = self.silent = self.length = 0
        self.discard = discard

    def push(self, pcm, speech):
        if not self.frames and not self.discard:
            if not speech:
                self.before.append(pcm)
                return
            self.frames.extend(self.before)
        self.silent = 0 if speech else self.silent + 1
        if not self.discard:
            self.frames.append(pcm)
            self.voiced += int(speech)
            self.length += 1
            if self.length - self.silent > 500:
                self.reset(discard=True)
        if self.silent >= 30:
            return self.finish()

    def finish(self):
        result = b''.join(self.frames) if self.voiced >= 15 and not self.discard else None
        tail = self.frames[-min(self.silent, 10):] if self.silent else []
        self.reset()
        self.before.extend(tail)
        return result


def wav_frames(path):
    with wave.open(path, 'rb') as wav:
        if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (RATE, 1, 2):
            raise ValueError('16 kHz 모노 PCM 16비트 WAV가 필요합니다')
        while data := wav.readframes(FRAME):
            yield data.ljust(FRAME * 2, b'\0')


def recognize(model, pcm):
    import numpy as np
    audio = np.frombuffer(pcm, dtype='<i2').astype(np.float32) / 32768
    # Bias vocabulary only. Give equal weight to both colors and never prime a quantity.
    segments, _ = model.transcribe(
        audio, language='ko', condition_on_previous_text=False,
        hotwords='빨강, 파랑, 빨간색, 파란색, 블록, 분류, 옮겨 줘, 분류하지 마, 취소', temperature=0.0)
    return ''.join(s.text for s in segments).strip()


class AudioInput:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(String, '/voice/transcript', 10)
        param = lambda name, default: node.declare_parameter(name, default).value
        self.mode = param('mode', 'mic')
        self.path = param('wav_path', '')
        self.device = param('device', -1)
        self.compute = param('compute', 'cpu')
        self.model_name = param('model', 'small')
        self.frames = queue.Queue(maxsize=600)
        self.seq = 0
        self.stop = threading.Event()
        self.seg = Segmenter()
        self.error = None

    def callback(self, data, count, timing, status):
        self.seq += 1
        if status or count != FRAME:
            return
        try:
            self.frames.put_nowait((self.seq, bytes(data)))
        except queue.Full:
            pass  # The next sequence gap invalidates the affected utterance.

    def emit(self, pcm):
        if pcm and not self.stop.is_set():
            text = recognize(self.model, pcm)
            if text and not self.stop.is_set() and rclpy.ok():
                msg = transcript(text)
                self.pub.publish(msg)
                self.node.get_logger().info(msg.data)

    def process(self, pcm):
        self.emit(self.seg.push(pcm, self.vad.is_speech(pcm, RATE)))

    def worker(self):
        try:
            import webrtcvad
            from faster_whisper import WhisperModel
            if self.mode not in ('mic', 'wav') or self.compute not in ('cpu', 'cuda'):
                raise ValueError('mode=mic/wav, compute=cpu/cuda')
            self.vad = webrtcvad.Vad(2)
            self.model = WhisperModel(self.model_name, device=self.compute,
                                      compute_type='int8' if self.compute == 'cpu' else 'float16')
            if self.mode == 'wav':
                for pcm in wav_frames(self.path):
                    if self.stop.is_set():
                        return
                    self.process(pcm)
                self.emit(self.seg.finish())
                self.pub.wait_for_all_acked(rclpy.duration.Duration(seconds=2))
                return

            import sounddevice as sd
            meter = self.node.create_publisher(Float32, '/voice/level_dbfs', 1)
            next_level = 0.0
            with sd.RawInputStream(device=None if self.device < 0 else self.device,
                                   samplerate=RATE, channels=1, dtype='int16',
                                   blocksize=FRAME, callback=self.callback) as stream:
                self.node.get_logger().info('마이크 준비 완료')
                last = 0
                while not self.stop.is_set():
                    try:
                        seq, pcm = self.frames.get(timeout=0.1)
                    except queue.Empty:
                        if not stream.active:
                            raise RuntimeError('마이크 스트림 중단')
                        continue
                    now = monotonic()
                    if now >= next_level:
                        rms = max(1, audioop.rms(pcm, 2))
                        meter.publish(Float32(data=20 * math.log10(rms / 32768)))
                        next_level = now + 0.08
                    if seq != last + 1:
                        self.seg.reset(discard=True)
                        self.node.get_logger().warning('오디오 누락, 침묵까지 발화 폐기')
                    last = seq
                    self.process(pcm)
        except Exception as exc:
            self.error = exc


def main():
    rclpy.init()
    node = Node('voice_stt')
    audio = AudioInput(node)
    thread = threading.Thread(target=audio.worker)
    thread.start()
    try:
        while thread.is_alive() and rclpy.ok():
            thread.join(0.1)
        if audio.error:
            raise audio.error
    except KeyboardInterrupt:
        pass
    finally:
        audio.stop.set()
        thread.join()
        node.destroy_node()
        rclpy.try_shutdown()
