#!/usr/bin/env python3
"""Render current sensor navigation I/O and perception diagrams (2026-11-28)."""
from pathlib import Path
import subprocess
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

ROOT = Path(__file__).resolve().parents[2]
FONT = subprocess.check_output(['fc-match', '-f', '%{file}', 'Noto Sans CJK KR'], text=True).strip()
FP = font_manager.FontProperties(fname=FONT)
plt.rcParams.update({'svg.fonttype': 'path', 'pdf.fonttype': 3})
COLORS = {'input':'#dceaf6', 'estimate':'#dceedd', 'perception':'#fff0bd', 'control':'#ffdfc0', 'safety':'#e4dcf3', 'output':'#d2eaf2'}

def canvas(w,h,title,subtitle):
    fig,ax=plt.subplots(figsize=(w/100,h/100))
    fig.subplots_adjust(0,0,1,1)
    ax.set(xlim=(0,w),ylim=(h,0));ax.axis('off')
    label(ax,50,46,title,25)
    label(ax,50,94,subtitle,12,'#58677a')
    return fig,ax

def label(ax,x,y,text,size=12,color='#243247'):
    from matplotlib.textpath import TextPath
    from matplotlib.patches import PathPatch
    from matplotlib.transforms import Affine2D
    for i,row in enumerate(text.split('\n')):
        if not row: continue
        path=TextPath((0,0),row,size=size*1.38,prop=FP)
        transform=Affine2D().scale(1,-1).translate(x,y+size*1.38+i*size*2.36)
        ax.add_patch(PathPatch(path,transform=transform+ax.transData,facecolor=color,lw=0))

def box(ax,x,y,w,h,title,body,kind):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0,rounding_size=12',facecolor=COLORS[kind],edgecolor='#42556c',lw=1.3))
    label(ax,x+20,y+18,title,15)
    label(ax,x+20,y+65,body,11.5)

def arrow(ax,x1,y1,x2,y2,dashed=False):
    ax.add_patch(FancyArrowPatch((x1,y1),(x2,y2),arrowstyle='-|>',mutation_scale=16,lw=1.6,color='#42556c',linestyle='--' if dashed else '-'))

def save(fig,name):
    base=ROOT/'docs/figures'/name
    for ext in ('svg','pdf','png'):
        fig.savefig(str(base)+'.'+ext,dpi=150,facecolor='white')
    plt.close(fig)

fig,ax=canvas(2000,1660,'현재 자율주행 알고리즘 — 센서 입력부터 최종 주행 명령까지',
    '2026-11-28 코드 기준  |  카메라 + LiDAR / 비학습 방식  |  센서 전용 2D 시뮬레이션 / 실차 통합 검증 미완료')
label(ax,50,140,'읽는 방법: 각 행은 왼쪽 → 오른쪽. [A]~[E]는 행 사이에서 공유하는 데이터 연결 포트입니다.',12)
x=[50,550,1050,1550];w=400;h=260
label(ax,50,190,'01  위치 추정 · 지도 작성 · 관측 기반 지도 정정',15)
y=230
cards=[
('LiDAR 관측','입력  /scan · LaserScan\n거리 배열 + 각도 + 시각 + frame\n\n처리  유효 반사점 → 2D 점 좌표\n출력  원본 scan [A] / SLAM용 복사본','input'),
('강건 키프레임 ICP','입력  연속 LiDAR 점 관측 [A]\n처리  점-직선 정합 · 잔차/퇴화 검사\n         최근 관측과 정합 합의 확인\n출력  추정 위치·방향·속도 [B]\n         Odometry + odom → base_link','estimate'),
('온라인 SLAM','입력  /mrider_sim/slam_scan\n         + 추정 위치 TF [B]\n처리  slam_toolbox 지도·위치 보정\n출력  /map · OccupancyGrid\n         map → odom 보정 TF','estimate'),
('관측 지도 재검증','입력  SLAM 지도 + scan [A] + TF\n처리  최근 scan 3회의 자유 공간 근거\n         과거 점유 정정 / 가려진 곳 보존\n출력  /navigation/observed_map [C]\n         /navigation/free_evidence','estimate')]
for xx,(title,body,kind) in zip(x,cards):box(ax,xx,y,w,h,title,body,kind)
for a,b in zip(x,x[1:]):arrow(ax,a+w,y+130,b,y+130)
label(ax,50,525,'02  인지 — 영상의 통행 후보 판정 + LiDAR 군집의 이동 예측',15)
y=565
cards=[
('카메라 · 동기 입력','입력  /camera/image_raw · rgb8\n         /camera/camera_info · K\n         scan [A] + 높이·pitch 보정\n처리  영상–scan 시각 매칭 / 계약 검사\n조건  왜곡 보정 영상 / 시각 차 ≤ 0.12 s','input'),
('기하 + 색상 + Watershed','입력  동기 영상 · scan · 보정값\n처리  지면 투영 → Lab 색상 씨앗\n         LiDAR 표면 씨앗 → 영역 분할\n출력  바닥/장애물/긴 표면/미확인 후보\n         labels · overlay → 표시/검증','perception'),
('카메라 통행 판정 [D]','입력  전방 하단 ROI의 후보 분포\n처리  바닥 후보 비율 > 0.65 검사\n         유효성 · 입력 지연 검사\n출력  /mrider_sim/camera_status\n         valid / clear / reason → 게이트','perception'),
('이동 장애물 추적 [E]','입력  scan [A] + 추정 위치 [B]\n처리  군집 대응 · 시간별 위치 적합\n         일정 속도 모델의 이동 추정\n출력  /mrider_sim/moving_obstacles\n         중심·반경·속도 → 예측 안전 검사','perception')]
for xx,(title,body,kind) in zip(x,cards):box(ax,xx,y,w,h,title,body,kind)
for a,b in zip(x[:2],x[1:3]):arrow(ax,a+w,y+130,b,y+130)
label(ax,50,855,'카메라는 물체 이름이나 절대 거리를 추론하지 않습니다. LiDAR가 거리·형상·이동의 근거를 제공합니다.',12,'#58677a')
label(ax,50,910,'03  목표 → 계획 → 추종 → 안전 판단 → 차량 운동',15)
y=950;h=310
cards=[
('목표 · 임무 관리','입력  /goal_pose + 지도 [C] + TF\n         arm/disarm + safety_state\n처리  대형 맵: 관측 공간 내 단계 목표\n         Nav2 준비 확인 / action 관리\n출력  ComputePathToPose 요청\n         승인 경로 → FollowPath 요청','control'),
('Smac Hybrid · 경로 승인','입력  목표 + 지도 [C] + scan [A]\n         + TF → Global costmap\n처리  전진 Dubins 경로 탐색\n         mission: 곡률·초기 추종 검사\n출력  승인된 nav_msgs/Path\n         /mrider_sim/planned_path 표시','control'),
('RPP · 경로 추종','입력  승인 경로 + Local costmap\n         + 추정 위치/속도 [B] + TF\n처리  전방 목표점 추종 / 곡률·접근 감속\n         관측 costmap · 충돌 검사\n출력  /mrider_sim/candidate_cmd_vel\n         Twist: 선속도 v / 각속도 ω','control'),
('최종 안전 게이트','입력  후보 Twist + [A][B][D][E]\n         주행 허가 + 임무 상태\n처리  신선도·조향·정지거리·차체 검사\n         이동 군집과 미래 교차 시 정지\n출력  /mrider_sim/command\n         Ackermann: 속도 v / 조향각 δ','safety')]
for xx,(title,body,kind) in zip(x,cards):box(ax,xx,y,w,h,title,body,kind)
for a,b in zip(x,x[1:]):arrow(ax,a+w,y+155,b,y+155)
box(ax,50,1340,900,165,'정지 · 조건부 재개 / mission ↔ safety gate',
    '장애물 정지 → 센서 정상·정지·전방 여유 3초 확인 → 허가 → 재계획\n자동 재개 활성 시만 적용. 재계획 실패 시 기존 승인 경로도 최신 관측으로 재검증해야 재사용.\n센서/명령 오류와 운영자 disarm은 자동 해제하지 않음.', 'safety')
box(ax,1050,1340,900,165,'모의 차량 · 센서 폐루프',
    '최종 Ackermann 명령 → 자전거 운동 모델 → 다음 RGB / LiDAR 관측 → 상단 입력\nGround Truth는 /evaluation/ground_truth 등 평가 경로로만 전달.\n제어에 정답 지도·위치·속도, encoder·IMU, 학습 모델을 입력하지 않음.', 'output')
arrow(ax,1750,1260,1750,1340)
arrow(ax,250,1260,250,1340,True)
label(ax,50,1550,'실선: 처리·데이터 흐름   점선: 상태·재개 제어   |   세부 토픽·제약: docs/current-autonomy-io.md',12)
label(ax,50,1590,'기존 sensor-only-navigation-pipeline의 단계·색상을 참고해 업데이트. 구현 구조를 설명하며 모든 시나리오 성공을 뜻하지 않습니다.',11,'#58677a')
save(fig,'current-autonomy-io')

fig,ax=canvas(1800,1110,'인지 방식 상세 — 무엇을 보고, 어떻게 판단하는가?',
    '현재 구현: 보정된 기하 + 전통 영상 처리 + LiDAR 군집 추적  |  신경망 의미 분할·객체 이름 분류·단안 깊이 추론 없음')
x=[50,650,1250];w=500;h=265;y=170
cards=[
('① 입력 정합·검증','입력  rgb8 영상 + CameraInfo K + scan\n         카메라 높이·pitch + laser 높이\n검사  왜곡 계수·frame·시각·유효 범위\n         영상–scan 시각 차 ≤ 0.12 s\n출력  동기화된 유효 입력 / 실패 사유','input'),
('② 기하와 색상으로 씨앗 생성','지면 후보: 픽셀 광선과 평면 바닥의 교점\nLiDAR 반사점보다 0.15 m 앞 영역을 지지\n지지된 하단 영역의 Lab 중앙값 → 바닥 씨앗\nLiDAR 반사점을 영상에 투영 → 비바닥 씨앗\n국소 직선성·길이 → 긴 표면(벽) 후보 씨앗','perception'),
('③ Watershed 영역 분할','영상 경계를 따라 씨앗 영역을 확장\n바닥은 기하 지지 + 색상 조건으로 재제한\n출력 /perception/labels (mono8)\n0 미확인 / 1 바닥 / 2 장애물 / 3 긴 표면\n각 라벨은 의미 확정이 아닌 후보','perception')]
for xx,(title,body,kind) in zip(x,cards):box(ax,xx,y,w,h,title,body,kind)
for a,b in zip(x,x[1:]):arrow(ax,a+w,y+130,b,y+130)
y=545
cards=[
('LiDAR의 별도 인지 경로','거리: scan의 유효 반사값 → 2D 점\n형상: costmap 점유·inflation + 차체 여유\n이동: 군집 대응 + 추정 odom에서 속도 적합\n예측: 일정 속도 이동과 후보 차량 궤적 교차\n사람/가구의 의미나 행동 의도는 분류하지 않음','estimate'),
('⑤ 최종 안전 판단','입력  camera_status + scan + 추정 odom\n         이동 군집 + 후보 명령 + 허가 상태\n검사  센서 신선도 / 차체 이동 영역 / 정지거리\n         예측 충돌 / 실현 가능한 조향각\n출력  감속·정지 또는 허용된 주행 명령','safety'),
('④ 전방 ROI 통행 조건','전방 하단 ROI: 가로 35~65%, 세로 70~95%\n바닥 후보 비율 > 0.65 → clear\n그 외 장애물 후보 비율·미확인 비율로 사유 구분\n출력 camera_status: valid / clear / reason\nlabels·overlay는 시각화·검증용','perception')]
for xx,(title,body,kind) in zip(x,cards):box(ax,xx,y,w,h,title,body,kind)
arrow(ax,1500,435,1500,545)
arrow(ax,1250,675,1150,675)
arrow(ax,550,675,650,675)
box(ax,50,880,1700,150,'판단의 범위',
    'RGB는 통행 후보를 보조 판정하고, 거리와 충돌 검사는 LiDAR 기하가 담당합니다. 카메라가 visual odometry를 계산하지 않습니다.\n평면 바닥·설치 보정·바닥 씨앗 가정이 필요합니다. 2D scan에 보이지 않는 낮은 물체·유리·단차와 실영상의 조명 변화는 검증 과제입니다.\n현재 센서 전용 시뮬레이션 구현이며 실제 카메라·A2M4-R2의 인지 정확도 검증을 완료한 것은 아닙니다.', 'output')
save(fig,'current-perception-detail')
