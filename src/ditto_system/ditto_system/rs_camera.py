"""
rs_camera.py

RealSense 파이프라인 공용 오픈/복구 헬퍼.

--------------------------------------------------------------------------
왜 필요한가 — 실기에서 확인된 장애 (2026-08-11)
--------------------------------------------------------------------------
이전 실행이 pipeline.stop() 없이 죽으면(크래시/Ctrl+C 강제종료) D435i가
스트리밍이 멈춘 비정상 상태로 남는다. 이 상태에서는 다음 실행에서
pipeline.start()는 "성공"하지만 wait_for_frames()가
"Frame didn't arrive within 5000" 으로 영원히 실패한다.
-> task_executor가 도구를 한 번도 못 보고 TOOL_NOT_FOUND로 끝나는 증상.

장치 hardware_reset() 후에는 같은 설정(640x480@30 color+depth)으로
정상 수신되는 것을 실기에서 확인했다. 그래서:

  start_pipeline():
    1) start 직후 첫 프레임 도착을 검증하고,
    2) 실패하면 hardware_reset() -> USB 재열거 대기 -> 재시도 (기본 3회),
    3) USB 2.x 연결이면 경고 출력 (대역폭 부족으로 타임아웃 잦음 —
       USB3(파란색) 포트 + USB3 규격 케이블 권장).

  restart_pipeline():
    실행 도중 타임아웃이 연속되면 기존 pipeline을 정리하고 reset 후
    재오픈한다 (러닝 중 자가 복구용).

rs.align 객체는 pipeline과 독립적인 processing block이라 pipeline을
재시작해도 그대로 재사용할 수 있다. intrinsics도 동일 장치/동일 스트림
설정이면 변하지 않으므로 다시 읽을 필요 없다.
"""

import time


def reset_devices(log=print):
    """연결된 모든 RealSense 장치를 hardware_reset하고 재열거를 기다린다."""
    import pyrealsense2 as rs
    try:
        ctx = rs.context()
        devs = ctx.query_devices()
        if devs.size() == 0:
            log("[camera] RealSense 장치를 찾지 못함 - USB 케이블/전원 확인 필요")
            return False
        for d in devs:
            name = d.get_info(rs.camera_info.name)
            log(f"[camera] hardware_reset: {name}")
            d.hardware_reset()
    except Exception as e:
        log(f"[camera] hardware_reset 실패: {e}")
        return False
    time.sleep(6.0)  # USB 재열거 대기 (실측 ~4초 + 여유)
    return True


def start_pipeline(width=640, height=480, fps=30,
                   first_frame_timeout_ms=5000, max_attempts=3, log=print):
    """검증된 RealSense pipeline을 연다. 반환: (pipeline, profile).

    첫 프레임이 실제로 도착하는지 확인한 뒤에야 반환하므로, 이 함수가
    성공하면 직후의 wait_for_frames()가 곧바로 타임아웃 나는 일은 없다.
    """
    import pyrealsense2 as rs

    last_err = None
    for attempt in range(1, max_attempts + 1):
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        try:
            profile = pipeline.start(config)
        except Exception as e:
            last_err = e
            log(f"[camera] pipeline.start 실패 (시도 {attempt}/{max_attempts}): {e}")
            reset_devices(log)
            continue

        try:
            usb = profile.get_device().get_info(rs.camera_info.usb_type_descriptor)
            if usb.startswith("2"):
                log(f"[camera 경고] USB {usb} 연결됨 - 대역폭 부족으로 프레임 타임아웃이 "
                    "잦을 수 있습니다. USB3(파란색) 포트 + USB3 케이블을 권장합니다.")
        except Exception:
            pass

        try:
            pipeline.wait_for_frames(first_frame_timeout_ms)
            if attempt > 1:
                log(f"[camera] 복구 성공 (시도 {attempt}회 만에 프레임 수신)")
            return pipeline, profile
        except Exception as e:
            last_err = e
            log(f"[camera] 첫 프레임 미도착 (시도 {attempt}/{max_attempts}): {e}")
            try:
                pipeline.stop()
            except Exception:
                pass
            reset_devices(log)

    raise RuntimeError(
        f"RealSense 카메라를 열지 못했습니다 ({max_attempts}회 시도, "
        f"마지막 오류: {last_err}). USB 케이블/포트를 확인하세요.")


def restart_pipeline(pipeline, width=640, height=480, fps=30, log=print):
    """실행 중 타임아웃 반복 시: 기존 pipeline 정리 -> reset -> 재오픈.
    반환: (새 pipeline, profile). 기존 rs.align/intrinsics는 재사용 가능."""
    try:
        pipeline.stop()
    except Exception:
        pass
    reset_devices(log)
    return start_pipeline(width, height, fps, log=log)
