# Dishwasher Automation (ROS2 Control & Recovery)

컨베이어–로봇–ROS2 연동으로 픽업·세척·적재 공정을 자동화하고, 충돌/오류 상황에서 Recovery 시나리오로 안전 복구하는 시스템입니다.

## Demo
- Full demo: [demo.mp4](assets/demo.mp4)  
- Recovery demo: ![recovery](assets/recovery.gif)

> Note: 하드웨어(로봇·컨베이어) 의존 프로젝트로, 본 레포는 제어 로직·구조·데모 자료 공유 목적입니다.

## What I did (Co-authored)
- 팀원과 함께 ROS2 기반 **공정 제어(Control) + 안전 복구(Recovery) 로직** 공동 설계·구현
- 이벤트 기반 상태 전이로 공정 순서를 안정화하고, 예외 상황에서 복구 루틴으로 안전하게 상태를 회복

## Pipeline (Flow)
![pipeline](assets/pipeline_flow.png)

## Key Features
- ROS2 이벤트 기반 상태머신으로 공정 단계(픽업→세척→물기제거→적재) 제어 흐름 구성
- 픽업/적재 안정화를 위한 자세·좌표 보정 및 파라미터 튜닝 반영
- 충돌/비정상 상태 감지 시 Recovery 모드 전환 및 홈/싱크 기준 복구 시나리오 수행
- 제한된 시간 제약에서도 우선순위를 정리해 핵심 기능 중심으로 안정 동작 확보

## Repo Structure
- `src/robot_control.py`: Control/Recovery 핵심 로직
- `assets/`: 플로우차트, 데모 영상/Recovery GIF

## Run (hardware required)
- 하드웨어(로봇·컨베이어) 환경에서 실행 가능
- 본 레포는 실행 재현보다는 **구조/로직/증거 자료** 공유에 초점을 둡니다.
