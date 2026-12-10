# 새 노트북 설치 안내 — 통합 설명서로 이동

**2026-12-10:** 설치와 현장 실행을 한 문서로 통합했다. Ubuntu 22.04 LTS / ROS 2 Humble / vehicle 1 / domain 11 기준이다.
**[실차 통합 설명서](real-world-test-guide.md)를 처음부터 순서대로 따른다.** 이 파일은 기존 링크를 위한 안내이며 별도 설치 절차가 아니다.

| 필요한 단계 | 통합 설명서 위치 |
|---|---|
| 현장 장비·역할·E/C 인계 | [1단계](real-world-test-guide.md#field-preparation) |
| OS·ROS 2 설치 | [2단계](real-world-test-guide.md#install-os) |
| Git clone·기존 checkout 갱신·오프라인 전달본 | [3단계](real-world-test-guide.md#source-transfer) |
| 의존성·고정 LiDAR driver | [4단계](real-world-test-guide.md#dependencies) |
| micro-ROS agent | [5단계](real-world-test-guide.md#install-agent) |
| install-real 빌드 | [6단계](real-world-test-guide.md#build-real) |
| 차량 없는 기능 시험 | [7단계](real-world-test-guide.md#software-test) |
| 매 터미널 환경·USB 장치·센서 단독 | [8단계](real-world-test-guide.md#devices) |
| 기록·실제 연결·보정·주행·종료 | [9단계 이후](real-world-test-guide.md#start-recording) |

Git 경로는 팀 저장소의 `sw/software-autonomy` 브랜치를 사용한다.
오프라인 전달은 3단계의 **12/10 mapping Git bundle·SHA256**을 사용한다.
12/08 전달본에는 이번 firmware 확인 조건·DDS 설정 변경이 없으므로 문서만 교체해 사용하지 않는다.
기존 설치·현장 보정은 덮어쓰지 않고 비교·검증한다.
