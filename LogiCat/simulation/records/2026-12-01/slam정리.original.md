>기존 SLAM 기술들의 작동 원리와 장단점을 조사하고, 자동화된 지도 생성 및 자율 탐색 기술을 비교 분석하여, 현재 프로젝트의 센서와 시뮬레이션 환경에 적합한 SLAM 및 Auto SLAM 아키텍처를 제안한다.

>기존에 검증된 SLAM 및 Autonomous Exploration 기술을 조사하고, 우리 프로젝트의 Isaac Sim 환경에서 재사용할 알고리즘과 구현체를 선정하여 Auto SLAM 시스템의 아키텍처를 확정한다.

# **SLAM 및 Auto SLAM 기술 분석과 구현 가이드**

이번 학습은 단순히 SLAM의 개념을 이해하는 수준을 넘어, 실제 UGV에 SLAM을 적용하고 최종적으로 **Auto SLAM 시스템을 직접 설계하고 구현할 수 있는 수준**을 목표로 진행하겠습니다.

특히 논문에서 제시하는 수학적 원리와 실제 로봇 소프트웨어의 구현 구조를 연결해서 설명하겠습니다.

핵심은 다음 두 가지를 구분하는 것입니다.

- **SLAM:** 로봇이 자신의 위치를 추정하면서 주변 환경의 지도를 만드는 기술
- **Auto SLAM:** 센서와 로봇의 상태를 파악하고, 적절한 SLAM 설정을 선택하며, 매핑 과정을 자동으로 실행하고 검증하는 시스템

Auto SLAM은 별도의 단일 SLAM 알고리즘을 의미하지 않습니다. 기존 SLAM 알고리즘을 자동화하고, 환경과 센서 상태에 맞춰 운용하는 상위 시스템에 가깝습니다.

# **1. 전체 학습 및 구현 로드맵**

먼저 전체 구조를 보여드리겠습니다.

## **SLAM → Auto SLAM 개발 로드맵**

1. **1단계. SLAM 기본 원리**
   - Localization과 Mapping
   - Odometry와 Sensor Fusion
   - 좌표계와 로봇의 자세
   - 확률 기반 상태 추정
2. **2단계. SLAM 수학 및 알고리즘**
   - Bayesian Filtering
   - EKF-SLAM
   - Particle Filter / FastSLAM
   - Graph-based SLAM
   - Loop Closure
   - Bundle Adjustment
3. **3단계. SLAM 시스템 구현**
   - LiDAR SLAM
   - Visual SLAM
   - Visual-Inertial SLAM
   - ROS 2 SLAM Toolbox
   - Cartographer / RTAB-Map
4. **4단계. Auto SLAM 설계**
   - 센서 자동 인식
   - 센서 데이터 품질 검사
   - SLAM 알고리즘 선택
   - 파라미터 자동 설정
   - 매핑 및 상태 모니터링
   - Loop Closure 검증
5. **5단계. 실제 UGV 적용**
   - ROS 2 노드 아키텍처
   - Nav2 연동
   - 자동 탐색 및 매핑
   - 지도 품질 평가
   - 실패 감지 및 복구

이번 답변에서는 전체 원리와 구현 구조를 먼저 상세하게 정리하겠습니다. 이후 실제 코드를 작성할 때는 각 단계별로 나누어 진행하는 것이 좋습니다.

# **2. SLAM이란 무엇인가?**

## **2.1 SLAM의 정의**

SLAM은 Simultaneous Localization and Mapping의 약자입니다.

한국어로는 동시적 위치 추정 및 지도 작성이라고 합니다.

쉽게 설명하겠습니다.

미지의 건물에 처음 투입된 UGV가 있다고 가정하겠습니다.

[What SLAM Really Is and Why It’s the Backbone of Autonomous Robots | by Hammad Zahid | Medium](https://images.openai.com/static-rsc-4/Bn_BdLrPZPfBK-mLzrUKgTs78aII8xJo1bef2VysUMViV2Kwvo7vS9NMpM4hdKd7-EcBsoBjmwz3DUZFpE6PcZYch4af8OrluOHdVQmLq-7RHZ40Y-weYi4x3auR5wLHOP_vFmbK6tIGyhcvjuEc4CiVQaikrQsafQQ-5cX3Onc?purpose=inline)

[medium.com](https://medium.com/%40hammadzahid1010/what-slam-really-is-and-why-its-the-backbone-of-autonomous-robots-6ac9e3bb3741?utm_source=chatgpt.com)

로봇에게는 다음 두 가지 문제가 있습니다.

1. 지금 내가 어디에 있는가?
2. 내 주변 환경은 어떻게 생겼는가?

일반적으로는 두 문제를 독립적으로 해결하기 어렵습니다.

예를 들어 로봇이 벽을 감지했다고 가정하겠습니다.

- 벽이 어디에 있는지 알아야 로봇의 위치를 추정할 수 있습니다.
- 로봇의 위치를 알아야 벽이 지도에서 어디에 있는지 기록할 수 있습니다.

즉, 서로가 서로의 정보를 필요로 합니다.

이러한 상호 의존성을 해결하는 것이 SLAM의 핵심입니다.

수학적으로는 다음과 같이 표현할 수 있습니다.

\\[ P(X\_{0:t},M\mid Z\_{0:t},U\_{0:t}) \\]

각 기호의 의미는 다음과 같습니다.

| 기호             | 의미                   |
| -------------- | -------------------- |
| \\(X\_{0:t}\\) | 시간에 따른 로봇의 위치와 자세    |
| \\(M\\)        | 환경 지도                |
| \\(Z\_{0:t}\\) | LiDAR, 카메라 등의 센서 측정값 |
| \\(U\_{0:t}\\) | 로봇의 제어 입력            |
| \\(P\\)        | 해당 상태가 실제일 확률        |

이 식은 SLAM의 가장 중요한 출발점입니다.

**센서 측정값과 로봇의 움직임 정보를 이용해 로봇의 궤적과 환경 지도를 동시에 추정한다**는 의미입니다.

## **2.2 Localization과 Mapping의 차이**

두 개념은 반드시 구분해야 합니다.

[/scan data being all over the place in RViz in a real robot - ROS Navigation In 5 Days - The Construct ROS Community](https://images.openai.com/static-rsc-4/S721OYSNv60B9h3Ra5L78LS054xpX7occ71A1CwE6sGishnFf0VvblQr-jUyNv2xkq98hN8vjBhKf52HD77PSoQjALeEGt8Z_8qmEk2q2goi1S3iRt4xSVVe8mrTXxXRJTQihb3lnamLjW6R8Gc3igruzIpqLPvxRuQL0JTufIQ?purpose=inline)

**Localization**

이미 만들어진 지도에서 로봇의 현재 위치를 추정합니다.

[SLAM Knowledge Tree | Yingnan Wang](https://images.openai.com/static-rsc-4/nTeWRQw_T8bw98eUQJ0q008-YtUMxfIuh_QomeLWw1KRabUnbfzgaeJUUwyyiZ5J8NmQGtEZATSQGFkdJ50rpMwJS75fVU4946E6u66BWiPCfEvZVznuJo066rJcqd8WYaVWgqvTy3fpWMKiJSRKhC2BNxbBBJMZK86zT-ToKRA?purpose=inline)

**Mapping**

로봇의 센서 정보를 이용해 새로운 환경 지도를 만듭니다.

예를 들어 다음과 같습니다.

- Localization: 이미 지도가 있는 건물에서 UGV가 현재 2층 복도에 있다는 것을 알아내는 작업
- Mapping: 처음 방문한 건물에서 벽, 복도, 장애물의 위치를 기록하는 작업
- SLAM: 지도를 만들면서 동시에 자신이 어느 위치에 있는지도 추정하는 작업

여기서 중요한 점은 SLAM으로 지도를 만든 다음에는 반드시 SLAM을 계속 실행해야 하는 것은 아니라는 것입니다.

일반적인 자율주행 시스템은 다음과 같이 작동합니다.

1. SLAM으로 지도를 제작합니다.
2. 지도를 저장합니다.
3. SLAM을 종료합니다.
4. Localization 시스템으로 기존 지도에서 위치를 추정합니다.
5. Nav2가 목적지까지 이동을 계획합니다.

# **3. SLAM이 작동하는 핵심 원리**

SLAM을 이해하려면 우선 로봇이 자신의 움직임을 어떻게 계산하는지 알아야 합니다.

## **3.1 Odometry: 로봇의 이동량 추정**

Odometry는 로봇의 이동량을 계산하는 기술입니다.

UGV에서는 일반적으로 바퀴의 회전량을 이용합니다.

[Webcam Controlled Rover](https://images.openai.com/static-rsc-4/4a-z0iBKieg7lBL3tQVRUhi8Py4kojeqC3vuN0y5sRmgZjXCaOezLt6YyOzYmSUI9Y7ymfbP2_zfeH6YnDRJrrLX8lQsO1oaHxnsC5h0G7sdoi3ULofE96fmgJ0lmVtpWub1LQ4jjfg-OrDqB9SQPukwScspA5rY_JoR6kuZ57U?purpose=inline)

[sridharanram2001.github.io](https://sridharanram2001.github.io/webcam_controller_rover.html?utm_source=chatgpt.com)

예를 들어 좌우 바퀴에 엔코더가 장착된 차동구동 로봇이 있다고 가정하겠습니다.

왼쪽 바퀴가 100회전하고 오른쪽 바퀴가 100회전했다면 로봇은 직진했을 가능성이 높습니다.

반대로 왼쪽 바퀴가 100회전하고 오른쪽 바퀴가 120회전했다면 로봇은 회전했을 가능성이 있습니다.

차동구동 로봇의 기본 운동학은 다음과 같습니다.

\\[ \Delta s=\frac{\Delta s_R+\Delta s_L}{2} \\]

\\[ \Delta\theta=\frac{\Delta s_R-\Delta s_L}{b} \\]

- \\(\Delta s\\): 로봇의 이동 거리
- \\(\Delta s_R\\): 오른쪽 바퀴의 이동 거리
- \\(\Delta s_L\\): 왼쪽 바퀴의 이동 거리
- \\(b\\): 좌우 바퀴 사이의 거리
- \\(\Delta\theta\\): 로봇의 회전량

로봇의 위치는 다음과 같이 갱신됩니다.

\\[ x\_{t+1}=x_t+\Delta s\cos\theta_t \\]

\\[ y\_{t+1}=y_t+\Delta s\sin\theta_t \\]

\\[ \theta\_{t+1}=\theta_t+\Delta\theta \\]

이렇게 계산한 위치가 Odometry입니다.

그런데 문제가 있습니다.

### **Odometry의 누적 오차**

실제 바퀴는 이론처럼 움직이지 않습니다.

- 바퀴가 미끄러집니다.
- 바닥의 마찰력이 달라집니다.
- 바퀴의 실제 지름이 정확하지 않습니다.
- 모터의 회전량과 실제 이동 거리가 차이 날 수 있습니다.

이러한 오차가 계속 누적됩니다.

[ตอนที่ 24: Odometry หุ่นยนต์รู้ได้อย่างไรว่าตัวเองอยู่ที่ไหน? | Wisit Knowledge Base](https://images.openai.com/static-rsc-4/AqkZGpIGdpiAR-BZEqKumye7Z09bbKRMIe1VfqQa-F_4fnykJT2UEHTFRoszQStw4W2cc8HFU2Ag2TNXVZAmll7rTRL-YfXGW_zO7QSurnm9E3YDqW76X6pHO0UOKhshEi_hJxmV-s0f6yrfGqP6azk_IZib905DGIfjluQ5KXI?purpose=inline)

[wisit.github.io](https://wisit.github.io/wisit-docs/docs/02-industrial-ai-automation/ros2-series/robot-odometry/?utm_source=chatgpt.com)

처음에는 1cm의 오차였더라도 계속 이동하면 10cm, 50cm, 1m 이상의 오차로 커질 수 있습니다.

이것을 Drift라고 합니다.

따라서 Odometry만으로는 장시간 정확한 위치를 유지하기 어렵습니다.

SLAM은 이 문제를 해결하기 위해 외부 센서의 관측값을 활용합니다.

## **3.2 Sensor Measurement: 주변 환경 관측**

UGV에서 주로 사용하는 센서는 다음과 같습니다.

[A 2D-Lidar-Equipped Unmanned Robot-Based Approach for Indoor Human Activity Detection](https://images.openai.com/static-rsc-4/3bk-6Ax2sAQ9Emw5ffARW1RI_BnaBPYqn4ojimcqrNEhORlKh_zBRXzXuyJr7I8FC5cHA39yBkUi8LqT6YJ4--nK-updPH7OwicAiWEqzKdqjflS_3hIcdJh7v42ADNtvcLkWkSuwmQgV8qaLKZ8RjiQeGJEIvHfsyt0gXPh5PI?purpose=inline)

**LiDAR**

레이저를 발사하고 물체에 반사되어 돌아오는 시간을 측정하여 거리를 계산합니다.

주변 벽과 장애물의 위치를 추정하는 데 사용합니다.

[Intel RealSense D435 Webcam - 30 fps - USB 3.0](https://images.openai.com/static-rsc-4/8DodiPyaXYvGemSwfGMtDLMTebpiKytk82vBPM4SaVsmoBJyzrxBqusWm75i3bZYFaT2oY9Pm8FV3vdMl4ABitEPkfafSzR1adM99q0YxcmE0QV6cs5UHxqrRY4WEYagzpKylxjkY3Ff8gemj2I8yBrK5zWPtxXCHszlOVuu35g?purpose=inline)

**RGB-D Camera**

컬러 영상과 깊이 정보를 제공합니다.

영상 속 물체의 위치와 3차원 구조를 추정할 수 있습니다.

[IMU760 9-Axis IMU Sensor | High-Precision Navigation & Attitude Module  – RobotDoo](https://images.openai.com/static-rsc-4/dm0H1zlYefIecWwa7I7ykncHDOuJrmzR5VKcECeFW8WQoO8v3EM5a5yihStksAS5O6VqVSSLlw_Fr14kUqSxwAkxoCSd49Hpt1roQM73p7G1kXgOuWwR-_g3bYwCyiV_q9wz098y1Bo6x0mmokkbgwDjKrtCEOd241R-NUJcUYU?purpose=inline)

**IMU**

가속도계와 자이로스코프를 이용해 가속도와 각속도를 측정합니다.

로봇의 회전과 움직임을 추정하는 데 사용합니다.

[Pololu 42x19mm Wheel and Encoder Set](https://images.openai.com/static-rsc-4/tZwimptC_6dR-JY0bnwKaWC68qq6d6uUrACwbeXfgpnlRM_OyG7_INvTS-BLQdUVc1jPV7E70gs-32oR_Jr-6NHDACI-T4FzYb2p8BSgvNR--XmYlayFsmwLsFkdB_e4hvOwBT9qvKNMVCMcUIwRv4l2T6OL0tcYJCh-fInid5s?purpose=inline)

**Wheel Encoder**

바퀴의 회전량을 측정합니다.

Odometry 계산의 기본 입력입니다.

각 센서에는 장단점이 있습니다.

| 센서           | 강점            | 약점                      |
| ------------ | ------------- | ----------------------- |
| LiDAR        | 거리 측정 정확도     | 유리, 검은 물체, 반사 환경 등에서 문제 |
| RGB Camera   | 풍부한 시각 정보     | 조명과 텍스처에 민감             |
| Depth Camera | 3D 거리 정보      | 측정 거리와 환경 제약            |
| IMU          | 높은 주기의 움직임 측정 | 적분에 따른 누적 오차            |
| Encoder      | 이동량 추정이 간단함   | 바퀴 미끄러짐                 |

따라서 실제 SLAM에서는 여러 센서를 조합하는 경우가 많습니다.

## **3.3 Sensor Fusion: 여러 센서의 정보를 결합**

Sensor Fusion은 여러 센서의 측정값을 결합해 더 정확한 상태를 추정하는 기술입니다.

예를 들어 다음과 같은 상황을 생각해 보겠습니다.

- Encoder: 로봇이 앞으로 1m 이동했다고 추정
- IMU: 로봇이 약 5도 회전했다고 측정
- LiDAR: 주변 벽과 비교했을 때 실제 이동량은 0.9m라고 추정

각각의 센서에는 오차가 있으므로 한 센서의 결과를 무조건 신뢰하면 안 됩니다.

센서별 측정 불확실성을 고려해 가장 가능성이 높은 상태를 계산해야 합니다.

이때 사용하는 대표적인 알고리즘이 EKF(Extended Kalman Filter)입니다.

\\[ \text{Prediction} \rightarrow \text{Measurement Update} \\]

1. Prediction: 이전 위치와 Odometry를 이용해 현재 위치를 예측합니다.
2. Measurement Update: 새로운 센서 관측값을 이용해 예측을 보정합니다.

예를 들어 바퀴가 미끄러졌다면 Encoder가 계산한 이동량과 LiDAR가 관측한 이동량 사이에 차이가 발생합니다. 필터는 센서의 불확실성을 고려해 예측값을 수정합니다.

다만 모든 SLAM이 EKF를 사용하는 것은 아닙니다. 현대적인 Graph-based SLAM은 여러 시점의 관측 관계를 그래프로 표현하고 최적화하는 방법을 주로 사용합니다.

# **4. SLAM의 수학적 핵심: 확률 기반 상태 추정**

앞에서 SLAM은 로봇의 위치와 지도를 동시에 추정하는 문제라고 설명했습니다.

그렇다면 실제 컴퓨터는 어떻게 계산할까요?

핵심은 **현재 위치를 하나의 확정된 값으로 취급하지 않고, 불확실성을 가진 확률분포로 취급하는 것**입니다.

이 부분은 Durrant-Whyte와 Bailey의 대표적인 SLAM 튜토리얼 논문에서 설명하는 핵심 이론입니다.

참고 논문:

\- Durrant-Whyte & Bailey, 2006, *Simultaneous Localisation and Mapping: Part I – The Essential Algorithms*.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://people.eecs.berkeley.edu\&sz=32)

people.eecs.berkeley.edu+1



## **4.1 Bayesian Filter**

Bayesian Filter는 새로운 정보가 들어올 때마다 기존의 추정값을 갱신하는 방법입니다.

예를 들어 UGV가 복도에서 직진하고 있다고 가정하겠습니다.

현재 로봇의 위치를 2m라고 추정하고 있습니다.

그런데 바퀴 Odometry는 2.2m 이동했다고 알려줍니다.

한편 LiDAR는 주변 벽과의 거리를 측정한 결과, 실제 위치가 2.1m 부근이라고 알려줍니다.

그러면 기존 추정값과 새로운 측정값을 결합해 현재 위치를 다시 계산합니다.

Bayesian Filter의 기본 원리는 다음과 같습니다.

\\[ P(x\mid z)=\frac{P(z\mid x)P(x)}{P(z)} \\]

각 항목은 다음과 같습니다.

| 항목               | 의미                      |
| ---------------- | ----------------------- |
| \\(P(x)\\)       | 사전 확률: 측정 전 예상          |
| \\(P(z\mid x)\\) | 우도: 해당 위치에서 관측값이 나올 가능성 |
| \\(P(x\mid z)\\) | 사후 확률: 관측 후 갱신된 추정      |
| \\(P(z)\\)       | 정규화 상수                  |

SLAM에서는 이것을 시간에 따라 반복합니다.

\\[ \text{Prediction} \rightarrow \text{Observation} \rightarrow \text{Update} \\]

이것이 SLAM 알고리즘의 기본적인 반복 구조입니다.

## **4.2 EKF-SLAM**

EKF는 Extended Kalman Filter의 약자입니다.

일반적인 칼만 필터는 시스템의 움직임과 센서 측정 관계가 선형이라는 가정에서 사용합니다.

하지만 로봇의 움직임은 비선형입니다.

예를 들어 로봇이 회전하는 경우 위치 변화는 현재 방향에 따라 달라집니다.

따라서 비선형 함수를 현재 추정 지점 주변에서 선형화하는 EKF를 사용합니다.

EKF-SLAM의 상태 벡터는 다음과 같이 구성할 수 있습니다.

\\[ X= \begin{bmatrix} x_r & y_r & \theta_r & x_1 & y_1 & x_2 & y_2 & \cdots \end{bmatrix}^{T} \\]

여기서

- \\(x_r,y_r,\theta_r\\): 로봇의 위치와 방향
- \\(x_i,y_i\\): 지도에 저장된 랜드마크의 위치

즉, 로봇의 위치뿐 아니라 주변 랜드마크의 위치까지 하나의 상태 벡터로 관리합니다.

EKF는 두 가지 주요 단계를 수행합니다.

**① Prediction**

로봇의 움직임을 바탕으로 위치와 불확실성을 예측합니다.

\\[ \hat{x}\_{k}^{-}=f(\hat{x}\_{k-1},u_k) \\]

\\[ P_k^{-}=F_kP\_{k-1}F_k^T+Q_k \\]

- \\(f\\): 로봇의 운동 모델
- \\(u_k\\): 이동 입력
- \\(F_k\\): 운동 모델의 Jacobian
- \\(P\\): 상태 불확실성
- \\(Q\\): 운동 모델의 잡음

**② Update**

센서의 관측값으로 예측 결과를 보정합니다.

\\[ K_k=P_k^-H_k^T(H_kP_k^-H_k^T+R_k)^{-1} \\]

\\[ \hat{x}\_k=\hat{x}\_k^-+ K_k(z_k-h(\hat{x}\_k^-)) \\]

여기서 \\(K_k\\)는 Kalman Gain입니다.

쉽게 말하면 예측값과 센서 측정값 중 어느 쪽을 얼마나 신뢰할 것인지 결정하는 가중치입니다.

EKF-SLAM은 SLAM의 기초 이론을 이해하기에 좋은 방법이지만, 지도에 포함된 랜드마크가 증가하면 공분산 행렬의 계산 비용이 커지는 문제가 있습니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://wiki.santafe.edu\&sz=32)

wiki.santafe.edu+1



## **4.3 Particle Filter와 FastSLAM**

다음은 Particle Filter입니다.

EKF가 하나의 추정값과 불확실성을 관리한다면, Particle Filter는 여러 개의 가능한 로봇 위치를 동시에 관리합니다.

[Robot Localization and the Particle Filter | by Maitreya Venkataswamy | Medium](https://images.openai.com/static-rsc-4/sy-uiMBzB7DEbwGruyZ2G4kRRrzJANOQ68gBxEyBmZ0pjakXNGp_5bMO8s4rxknJAaN4m8uYXgzJRepZli7BPRd3QzrOuMBdyx9PTwUSXkqRLh-1UONC9B2tnw6m9qE88z4MT-oydXYkKXhq5PWb2UNEYq34J18vCDluTPVcYu4?purpose=inline)

[maitreyakv.medium.com](https://maitreyakv.medium.com/robot-localization-and-the-particle-filter-ef8198fc38e6?utm_source=chatgpt.com)

예를 들어 로봇이 복도에서 이동하고 있지만 정확한 위치를 모른다고 가정하겠습니다.

Particle Filter는 여러 개의 입자(Particle)를 생성합니다.

각 입자는 다음과 같은 가설을 나타냅니다.

- 입자 A: 로봇이 2m 지점에 있다.
- 입자 B: 로봇이 2.2m 지점에 있다.
- 입자 C: 로봇이 2.5m 지점에 있다.

새로운 센서 데이터가 들어오면 실제 관측값과 일치하는 입자에 높은 가중치를 부여합니다.

이후 가중치가 높은 입자들을 중심으로 다음 추정을 진행합니다.

### **FastSLAM의 핵심**

FastSLAM은 Rao-Blackwellized Particle Filter(RBPF)를 활용합니다.

핵심 아이디어는 다음과 같습니다.

- Particle마다 로봇의 이동 궤적을 추정합니다.
- 각 Particle은 자신만의 환경 지도를 관리합니다.
- 조건부 독립성을 활용하여 계산 문제를 분리합니다.

Grisetti, Stachniss, Burgard의 연구에서는 관측값을 반영한 제안 분포와 적응형 샘플링 등을 이용해 필요한 Particle 수를 줄이고 계산 효율을 개선했습니다.

대표적인 구현이 GMapping입니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://www.sciencedirect.com\&sz=32)

사이언스다이렉트+2



[SLAM | Husarion](https://images.openai.com/static-rsc-4/byAH72tWjeaWdAbFms-PNTve5ge-mqsLJfjEK2SyJQBRfMUd3hrtkcdJ1SYmjJ8lkdGAZ52VN_K4XeWY-HGKbCfkEd1KHWDI-Nb5JaMngUwQwt1fVe-Tyy_Jh1L0rtiRxFWpEtN_wT9NQodV0j07GxyDzn4R2BdJhRWPAeNtLHM?purpose=inline)

[husarion.com](https://husarion.com/tutorials/ros-tutorials/8-slam/?utm_source=chatgpt.com)

**EKF와 FastSLAM의 차이**

| 구분     | EKF-SLAM   | FastSLAM          |
| ------ | ---------- | ----------------- |
| 추정 방식  | 단일 확률 추정   | 여러 Particle       |
| 지도 관리  | 공동 상태 벡터   | Particle별 지도      |
| 장점     | 수학적으로 직관적  | 비선형 문제에 유연        |
| 단점     | 큰 상태 행렬 계산 | Particle 수에 따른 계산 |
| 대표적 활용 | SLAM 이론 연구 | GMapping          |

## **4.4 Graph-based SLAM**

이제 현대 SLAM을 이해하기 위해 가장 중요한 부분으로 넘어가겠습니다.

**Graph-based SLAM은 로봇의 이동 경로와 센서 관측 관계를 그래프 형태로 구성하고, 전체 오차가 최소가 되도록 위치를 최적화하는 방법입니다.**

[Publications | Xu Jie 徐杰](https://images.openai.com/static-rsc-4/Wb97a7UQAzA-sUeAvywvQ-nGJnCNaFeLKwSm7UmBA6I2Sv6uo-MloBt_ZXcxJuZinWtWdeFgyb6bHHeAUjdw7wzgZDR_abiCBwjKBNih_gsxbPKHkIZWdFQs7zIyDIk12MEfu1ugkdvK2z3tdYDWUMU7C5WGP3UDCTfU79RAb6M?purpose=inline)

[jiejie567.github.io](https://jiejie567.github.io/publications/?utm_source=chatgpt.com)

그래프에는 두 가지 요소가 있습니다.

- Node: 특정 시점의 로봇 위치
- Edge: 두 위치 사이의 상대적인 이동 관계 또는 관측 관계

예를 들어 UGV가 다음과 같이 이동했다고 가정하겠습니다.

\\[ X_0\rightarrow X_1\rightarrow X_2\rightarrow X_3 \\]

각 위치 사이에는 Odometry로 계산한 이동 관계가 있습니다.

그런데 로봇이 출발 지점으로 돌아왔습니다.

LiDAR 또는 카메라가 과거에 방문했던 장소와 동일한 장소라는 사실을 발견했습니다.

그러면 다음과 같은 추가 관계가 생깁니다.

\\[ X_3\approx X_0 \\]

이것을 그래프의 새로운 Edge로 추가합니다.

그 후 전체 그래프를 최적화합니다.

### **Pose Graph Optimization**

Graph-based SLAM의 목적함수는 일반적으로 다음과 같이 표현됩니다.

\\[ \boxed{ X^\*=\arg\min_X \sum\_{(i,j)\in E} e\_{ij}^{T}\Omega\_{ij}e\_{ij} } \\]

각 항목의 의미는 다음과 같습니다.

| 기호                 | 의미                  |
| ------------------ | ------------------- |
| \\(X\\)            | 최적화 대상 로봇 위치        |
| \\(E\\)            | 그래프의 연결 관계          |
| \\(e\_{ij}\\)      | 예측 이동과 실제 관측 이동의 차이 |
| \\(\Omega\_{ij}\\) | 해당 측정값의 신뢰도         |
| \\(X^\*\\)         | 최적화된 위치             |

쉽게 말해, 로봇이 이동하면서 발생한 오차를 그래프 전체에 걸쳐 분배하여 가장 일관성 있는 이동 경로를 찾아내는 것입니다.

여기서 중요한 특징이 있습니다.

과거의 위치를 수정하면 해당 위치를 기준으로 작성한 지도도 함께 수정됩니다.

이러한 방식은 대규모 지도 작성에 유리합니다.

현대 SLAM의 대표적인 접근 방식 중 하나이며 Cartographer와 SLAM Toolbox 등이 이 계열의 최적화 기법을 활용합니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://research.google\&sz=32)

research.google+1



# **5. Loop Closure: SLAM의 핵심 기술**

Loop Closure는 SLAM의 정확도에 큰 영향을 미치는 기술입니다.

한국어로는 폐루프 검출 또는 루프 클로저라고 합니다.

## **5.1 왜 필요한가?**

UGV가 사각형 모양의 건물을 한 바퀴 돌았다고 가정하겠습니다.

[Graph-based SLAM basics. Simultaneous Localization and Mapping… | by Rustam | Medium](https://images.openai.com/static-rsc-4/fdQGCN1TuNEkJ27EULsfSFg0h3DmR4xLc-8mSC2z4Eg6AGfHOppdPMvahDzThZ4WnCTLEsEo4HjIDDmvCr-otGcu-kTtZ3xJDThDt31OAV1jMecSUC2bIWPs-wHikQhBLlljTxP-7wLz-Aw5XorzHfrirGE3YqV05T5rY3TZrvk?purpose=inline)

[medium.com](https://medium.com/%40fatlip/graph-based-slam-basics-f84501525f24?utm_source=chatgpt.com)

로봇이 실제로는 출발 지점에 돌아왔지만 Odometry 오차가 누적되어 계산된 위치는 출발점에서 벗어날 수 있습니다.

이때 SLAM이 다음 사실을 발견합니다.

"지금 관측한 장소는 이전에 방문했던 장소와 동일하다."

그러면 이전 위치와 현재 위치를 연결하는 새로운 제약조건을 생성합니다.

이후 Pose Graph Optimization을 수행하여 누적 오차를 수정합니다.

## **5.2 Loop Closure는 어떻게 구현하는가?**

대표적인 방법은 다음과 같습니다.

**1. Scan Matching**

현재 LiDAR 스캔과 과거의 스캔 또는 Submap을 비교합니다.

대표적인 알고리즘:

- ICP (Iterative Closest Point)
- Point-to-Line Matching
- Correlative Scan Matching

**2. Place Recognition**

현재 장소가 과거에 방문했던 장소인지 판별합니다.

Visual SLAM에서는 이미지의 특징점이나 Bag of Visual Words 등을 이용할 수 있습니다.

**3. Geometric Verification**

동일 장소라고 판단한 결과가 실제 기하학적 구조와 일치하는지 검증합니다.

**4. Graph Optimization**

검증이 완료되면 Loop Closure Edge를 생성하고 전체 그래프를 최적화합니다.

여기서 주의할 점이 있습니다.

잘못된 Loop Closure는 오히려 지도를 크게 망가뜨릴 수 있습니다. 따라서 단순히 비슷한 이미지나 LiDAR 스캔이 발견됐다는 이유만으로 연결해서는 안 됩니다.

Durrant-Whyte와 Bailey의 Part II 논문도 Data Association을 SLAM의 주요 난제로 다룹니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://www.cic.ipn.mx\&sz=32)

IPN+1



# **6. SLAM 알고리즘의 종류와 실제 구현체**

이제 지금까지 배운 이론이 실제 소프트웨어에서 어떻게 구현되는지 살펴보겠습니다.

## **대표적인 SLAM 알고리즘**

**1. GMapping**

2D LiDAR

Rao-Blackwellized Particle Filter 기반. 전통적인 2D Grid Mapping에 사용됩니다.

[基于ROS-Noetic的Gmapping等四种SLAM建图方法与Dijkstra等两种导航算法的实验与分析 - 技术栈](https://images.openai.com/static-rsc-4/9XVIrWyycO-w2agaudv7aa5ep5fvMV1ZNx1yDagLVcUkFOzRQ_5HQThH7GWDrJFZoQabKUDenLjgHynnNpc2GhNXYES99rA64tcbXehbr_dJa3h-vYG0qyn5xe9T6moUgFzYJb62xvBlss2GL6V7fCFCbuljB11tzOilwi-EkA8?purpose=inline)

[jishuzhan.net](https://jishuzhan.net/article/2057983944901627905?utm_source=chatgpt.com)

**2. Cartographer**

2D / 3D LiDAR

Scan Matching, Submap, Pose Graph Optimization을 활용합니다.

[SLAM with Google Cartographer | sheaffej’s Projects](https://images.openai.com/static-rsc-4/z43Ek_X1g_8vJTIX309P-xMZ2KvqFm-yLyfCLwTSjri2eQ8WTQtIIwOVo9oiyrqL20dpftLbk8EdgqJ_qxSN6ET9bFTuKQd5wYHBeJyiFZ6XOvMp7TxO1Vq6npKXfVx_f8SdPDNcrUouOKVLHTrnlffwQn7pEujTlONvZp5cz-I?purpose=inline)

[sheaffej.github.io](https://sheaffej.github.io/b2/slam/slam-with-cartographer.html?utm_source=chatgpt.com)

**3. SLAM Toolbox**

ROS 2 2D SLAM

Pose Graph 기반. 온라인 매핑, Localization, 지도 저장 및 장기 지도 관리 기능을 제공합니다.

[ROS2 Navigation2 \~slam-toolboxでSLAMする\~ #nav2 - Qiita](https://images.openai.com/static-rsc-4/oVm2nGCWm0ollnKTPCGYzYWvuyQorGyXleuI-kYKTXQb-PP-mLlq9cs2KUaBrBKO4M2p6tJFnxlHSh4ELK2NOHGGJ77AndVwp1zQ_AYSzFYRIQBYs-UjWPmVaiWQZWbBiRAJajBgNLT2Jj-ziolBxw06kHIMsa6ZPLH497B9xj0?purpose=inline)

[qiita.com](https://qiita.com/porizou1/items/152ad3829e84a9ba0355?utm_source=chatgpt.com)

**4. RTAB-Map**

Visual / RGB-D / LiDAR

외관 기반 장소 인식과 메모리 관리, 다양한 센서 조합을 지원합니다.

[Multi session · introlab/rtabmap Wiki · GitHub](https://images.openai.com/static-rsc-4/ZE1xvIUYAMt3qVvXDJXkrrGa9gyqHYJ18GPbT-fO2e0Li3nl0q7MRnwg6H9JoWX4cPL8RUYd52IPh1e-Shxn6dQybfN4xd4ZnoRpPG49A8QAmtiw5DwF_s4IJy16QPTqJYSAGxv2qmwCO338WWhaeeFE7_yg32PtnxovtuZtUh8?purpose=inline)

[github.com](https://github.com/introlab/rtabmap/wiki/Multi-session?utm_source=chatgpt.com)

**5. ORB-SLAM3**

Visual / Visual-Inertial

Monocular, Stereo, RGB-D 카메라와 IMU를 지원하는 Feature-based SLAM입니다.

[MATOM.AI | Introduction and application of ORB-SLAM3](https://images.openai.com/static-rsc-4/GTT3d91sNCwgFAqphf9hpJR2TejJQroAs1-32l3VOznH8kDp94NuWUwnO6z2picb2VLoYm8OFGZLAtMl7LX3gMNFVHPWP-4ZdJ5ucQ4trYBbvCRfppFtGTljEiGUaTdBRlcza-lzWohDtZPxqQLhz4FDoBBKu8X-c3jtORU0eC8?purpose=inline)

[matom.ai](https://matom.ai/insights/slam/?utm_source=chatgpt.com)

특히 ORB-SLAM3 논문은 Visual-Inertial SLAM을 이해하기 위한 중요한 자료입니다.

Campos et al., 2021, *ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial, and Multimap SLAM*.

이 논문에서 중요한 부분은 다음과 같습니다.

- Feature Tracking
- Local Mapping
- IMU Preintegration
- Bundle Adjustment
- Loop Closing
- Relocalization
- Multi-map Management

Visual SLAM과 IMU를 결합하고, MAP(Maximum A Posteriori) 추정 및 최적화를 통해 위치와 지도를 개선합니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://doi.org\&sz=32)

DOI



# **7. Auto SLAM이란 무엇인가?**

이제 본격적으로 Auto SLAM으로 넘어가겠습니다.

먼저 중요한 사실부터 말씀드리겠습니다.

**Auto SLAM은 SLAM 알고리즘을 직접 개발하는 것과는 다른 문제입니다.**

기존 SLAM은 사람이 센서와 설정을 준비하고 실행하는 경우가 일반적입니다.

반면 Auto SLAM은 이러한 준비와 운용 과정을 시스템이 자동으로 수행하도록 만드는 것입니다.

## **7.1 일반 SLAM과 Auto SLAM 비교**

| 일반 SLAM      | Auto SLAM    |
| ------------ | ------------ |
| 사람이 센서 선택    | 센서 자동 인식     |
| 사람이 설정 파일 작성 | 파라미터 자동 구성   |
| 사람이 SLAM 실행  | 조건에 따라 자동 실행 |
| 사람이 데이터 확인   | 데이터 품질 자동 검사 |
| 사람이 실패 판단    | 실패 자동 감지     |
| 사람이 재시작      | 자동 복구 및 재시도  |
| 사람이 지도 평가    | 지도 품질 자동 평가  |

예를 들어 다음과 같은 상황을 생각해 보겠습니다.

UGV의 전원을 켭니다.

Auto SLAM 시스템은 다음 작업을 수행합니다.

1. LiDAR가 연결되었는지 확인합니다.
2. IMU가 정상적으로 데이터를 전송하는지 확인합니다.
3. Odometry 토픽을 확인합니다.
4. TF 좌표계가 정상적으로 구성되었는지 확인합니다.
5. 센서 데이터의 주기와 지연을 검사합니다.
6. 사용 가능한 SLAM 알고리즘을 선택합니다.
7. 적절한 파라미터를 적용합니다.
8. SLAM을 실행합니다.
9. 지도를 작성합니다.
10. 지도 품질을 평가합니다.
11. 문제가 발생하면 원인을 분류하고 재시도합니다.

이러한 기능을 하나의 상위 시스템으로 구성하는 것이 Auto SLAM입니다.

# **8. Auto SLAM을 구현하기 위해 필요한 기술**

Auto SLAM을 구현하려면 단순히 SLAM 알고리즘을 실행하는 것 이상의 기술이 필요합니다.

다음 7개 분야를 준비해야 합니다.

## **Auto SLAM 핵심 기술 스택**

# **01**

**Sensor Management**

센서 연결, 인식, 드라이버 실행 및 데이터 검증

# **02**

**State Estimation**

Odometry, IMU, EKF, Sensor Fusion

# **03**

**SLAM Algorithm**

Scan Matching, Feature Tracking, Pose Graph

# **04**

**Parameter Optimization**

환경과 센서 상태에 맞는 파라미터 설정

# **05**

**Autonomous Exploration**

로봇이 이동하면서 매핑할 장소를 스스로 결정

# **06**

**Map Quality Evaluation**

지도 정확도, 일관성, 커버리지 및 실패 평가

# **07**

**System Orchestration**

ROS 2 노드 관리, 상태 감시, 오류 복구

## **8.1 Sensor Management**

첫 번째는 센서 관리입니다.

Auto SLAM이 작동하려면 로봇에 어떤 센서가 연결되어 있는지 알아야 합니다.

예를 들어 다음과 같은 센서 구성을 생각해 보겠습니다.

| 센서           | ROS 2 데이터                 |
| ------------ | ------------------------- |
| LiDAR        | `/scan`                   |
| IMU          | `/imu/data`               |
| Encoder      | `/wheel/odometry`         |
| Depth Camera | `/camera/depth/image_raw` |
| RGB Camera   | `/camera/color/image_raw` |

센서가 연결되어 있다고 해서 정상 작동하는 것은 아닙니다.

다음 항목들을 확인해야 합니다.

- 토픽이 존재하는가?
- 데이터가 실제로 들어오는가?
- 메시지 주기가 정상인가?
- Timestamp가 정상인가?
- NaN 또는 Inf 값이 존재하는가?
- 센서의 Frame ID가 올바른가?
- 센서의 위치와 방향을 나타내는 TF가 존재하는가?

예를 들어 LiDAR가 10Hz로 작동해야 하는데 실제로는 2Hz만 들어온다면 SLAM을 정상적으로 시작하지 않는 것이 좋습니다.

따라서 Sensor Health Monitoring 노드가 필요합니다.

## **8.2 State Estimation**

두 번째는 로봇의 위치 추정입니다.

실제 UGV에서는 다음과 같은 구조를 권장합니다.

[Enhancing Robotic Localization with IMUs | Arrow.com](https://images.openai.com/static-rsc-4/Tx8NcAKOTPljvgt0DTamIDtR4PEyscyzY1W0WVTB8dwHN4uonD3DmuLb8OBEyzERSGaCl2BKV6l7V5s39atHbyCq_bRrchlTLarEYMQub9XXkwZnPzEMJDD5urJ5optjA4fbMXD-kC2wGkxt5253gOU5JSWHZguqZlXbW_Y2-QY?purpose=inline)

[arrow.com](https://www.arrow.com/en/research-and-events/articles/enhancing-robotic-localization-with-imus-a-fundamental-technology-for-precise-navigation?utm_source=chatgpt.com)

```
Wheel Encoder
      |
      v
Wheel Odometry --------+
                       |
                       v
                    EKF Node
                       ^
                       |
IMU ------------------+
                       |
                       v
               /odometry/filtered
```

ROS 2에서는 `robot_localization` 패키지를 활용할 수 있습니다.

여기서 반드시 알아야 할 좌표계가 있습니다.

| 좌표계         | 역할                                 |
| ----------- | ---------------------------------- |
| `map`       | SLAM이 관리하는 전역 좌표                   |
| `odom`      | 단기적으로 부드럽지만 시간이 지나면 Drift가 발생하는 좌표 |
| `base_link` | 로봇 본체의 기준 좌표                       |
| `laser`     | LiDAR의 기준 좌표                       |
| `imu_link`  | IMU의 기준 좌표                         |

일반적인 TF 구조는 다음과 같습니다.

```
map
 └── odom
      └── base_link
           ├── laser
           └── imu_link
```

여기서 중요한 원칙은 다음과 같습니다.

- Odometry 또는 EKF가 `odom → base_link`를 제공합니다.
- SLAM이 `map → odom`을 보정합니다.
- 센서의 고정 위치는 URDF 또는 정적 TF로 표현합니다.

이 구조가 올바르지 않으면 SLAM이 정상적으로 작동하지 않을 수 있습니다.

## **8.3 SLAM Algorithm Selection**

세 번째는 SLAM 알고리즘 자동 선택입니다.

Auto SLAM은 센서 구성을 기반으로 실행 가능한 알고리즘을 선택할 수 있습니다.

| 센서 구성               | 후보 알고리즘              |
| ------------------- | -------------------- |
| 2D LiDAR + Odometry | SLAM Toolbox         |
| 2D LiDAR + Odometry | Cartographer 2D      |
| 3D LiDAR + IMU      | Cartographer 3D 등    |
| RGB-D Camera        | RTAB-Map, RGB-D SLAM |
| Stereo Camera + IMU | ORB-SLAM3            |
| RGB Camera 단독       | ORB-SLAM3 Monocular  |

단, 자동 선택은 센서 종류만 보고 결정해서는 안 됩니다.

예를 들어 RGB-D 카메라가 있더라도 깊이 측정 거리가 너무 짧거나 텍스처가 부족하면 해당 알고리즘의 성능이 떨어질 수 있습니다.

따라서 센서 성능과 환경 조건까지 고려해야 합니다.

## **8.4 Parameter Optimization**

네 번째는 파라미터 자동 설정입니다.

실제 SLAM 알고리즘에는 수많은 파라미터가 존재합니다.

예를 들어 SLAM Toolbox에서는 다음과 같은 설정을 고려할 수 있습니다.

- Scan Matching 관련 설정
- 최소 이동 거리
- 최소 회전량
- Loop Closure 관련 설정
- Search Space
- Solver 설정
- Map Resolution

Auto SLAM에서는 다음과 같은 절차를 구현할 수 있습니다.

1. 센서의 측정 주기를 확인합니다.
2. 로봇의 이동 속도를 확인합니다.
3. 환경의 복잡도를 분석합니다.
4. 기본 파라미터를 설정합니다.
5. 짧은 구간을 매핑합니다.
6. 지도 품질을 평가합니다.
7. 품질이 낮으면 파라미터를 조정합니다.
8. 다시 매핑하여 결과를 비교합니다.

여기서 중요한 점은 무작정 파라미터를 바꾸는 것이 아니라, 각 파라미터가 결과에 미치는 영향을 실험적으로 확인해야 한다는 것입니다.

예를 들어 LiDAR 스캔의 움직임이 너무 빠르면 Scan Matching이 실패할 수 있습니다. 이 경우 로봇의 이동 속도, 스캔 주기, Matching Search Range 등을 함께 고려해야 합니다.

## **8.5 Autonomous Exploration**

다섯 번째는 자율 탐색입니다.

여기서 SLAM과 Auto SLAM의 차이가 더욱 뚜렷해집니다.

일반적인 SLAM은 사람이 로봇을 움직여 주면 지도를 만듭니다.

하지만 자율 탐색 시스템은 로봇이 어디로 이동해야 지도를 더 많이 확보할 수 있는지 스스로 판단합니다.

[Optimal Frontier-Based Autonomous Exploration in Unconstructed Environment Using RGB-D Sensor](https://images.openai.com/static-rsc-4/Nzdj8r3tepFt5brmGN6pf3UBtVpFKuT6BRoDwM7VQfTPUqnqk8mb0K-kAqtgA-8fKBVYATqY_sJqdP1sULdrfh6Ri9boDCQJrcpgRNGzCZ9G_w-45Sd1qfjNjmDmWMvWuvN2BzjGHr75sCJ0hqDvFxCbWBiGvBTs88NbG0zdtJQ?purpose=inline)

[mdpi.com](https://www.mdpi.com/1424-8220/20/22/6507?utm_source=chatgpt.com)

대표적인 개념은 Frontier Exploration입니다.

Frontier는 이미 지도가 작성된 영역과 아직 탐색하지 않은 영역의 경계입니다.

예를 들어 복도를 탐색한 UGV가 아직 지도가 없는 방의 입구에 도착했다고 가정하겠습니다.

시스템은 이 경계를 발견하고 탐색 목표로 설정합니다.

작동 원리는 다음과 같습니다.

1. 현재 Occupancy Grid Map을 가져옵니다.
2. Free와 Unknown 영역을 구분합니다.
3. Free와 Unknown이 인접한 영역을 탐색합니다.
4. Frontier 후보를 생성합니다.
5. 후보 중 하나를 목표 위치로 선택합니다.
6. Nav2에 이동 목표를 전달합니다.
7. 로봇이 이동하면서 지도를 갱신합니다.
8. 새로운 Frontier를 다시 탐색합니다.

이 과정이 반복됩니다.

대표적인 연구 분야로 Frontier-Based Exploration이 있으며, ROS 2에서는 Nav2와 Frontier Exploration 노드를 조합하는 방식으로 구현할 수 있습니다.

## **8.6 Map Quality Evaluation**

여섯 번째는 지도 품질 평가입니다.

이 부분은 Auto SLAM에서 매우 중요합니다.

단순히 지도가 생성되었다고 해서 성공한 것은 아닙니다.

예를 들어 지도에 벽이 두 개로 겹쳐서 표현되거나, 실제로 연결된 복도가 끊어져 있다면 지도 품질이 낮은 것입니다.

Auto SLAM은 이러한 문제를 자동으로 확인할 수 있어야 합니다.

대표적인 평가 지표는 다음과 같습니다.

| 지표                     | 평가 내용           |
| ---------------------- | --------------- |
| Map Coverage           | 탐색한 영역의 비율      |
| Occupancy Consistency  | 벽과 빈 공간의 일관성    |
| Loop Closure Error     | 루프 폐쇄 전후의 위치 오차 |
| Trajectory Consistency | 로봇의 이동 경로 일관성   |
| Localization Stability | 위치 추정 안정성       |
| Processing Time        | 실시간 처리 가능 여부    |

가능하다면 Ground Truth와 비교하여 ATE(Absolute Trajectory Error), RPE(Relative Pose Error)도 계산하는 것이 좋습니다.

단, Ground Truth가 없는 실제 환경에서는 ATE를 직접 계산할 수 없으므로 다른 품질 지표를 함께 사용해야 합니다.

## **8.7 System Orchestration**

마지막은 전체 시스템 관리입니다.

센서가 정상적으로 작동하고, SLAM이 실행되더라도 전체 시스템을 관리할 상위 노드가 필요합니다.

이것이 Auto SLAM Manager입니다.

이 노드는 다음과 같은 역할을 합니다.

- 센서 상태 확인
- SLAM 알고리즘 선택
- 설정 파일 생성 또는 선택
- SLAM 실행 및 종료
- 상태 모니터링
- 실패 감지
- 재시작
- 지도 저장

이러한 기능을 ROS 2 Lifecycle Node, Launch System, Service, Action 등을 조합하여 구현할 수 있습니다.

# **9. Auto SLAM 전체 시스템 아키텍처**

지금까지 설명한 내용을 실제 ROS 2 시스템으로 구성해 보겠습니다.

[# 01 The Classical Path: Getting SLAM Mapping and Autonomous Exploration Working from Scratch | by Runfeng Ling | Mar, 2026 | Medium](https://images.openai.com/static-rsc-4/X7mBT4P4bz5ax0TUVQCNU0IKqMkhuQcJZW807Uwmw96OgLP39Iu_QzNmCL9ocpNJIYBT4t0id9BYWDl3uVLLeTF_kOMX2OnVHQ-AzhMdP9-OeoVC9kqhT1DvAzfz1Rs4RZJ7hcTv8WfmvSgodmZGX5Zw7HGF34qs5x7b-6a1ScE?purpose=inline)

[medium.com](https://medium.com/%40qq693180059lrf/01-the-classical-path-getting-slam-mapping-and-autonomous-exploration-working-from-scratch-b9441cb13c8f?utm_source=chatgpt.com)

다음은 제가 권장하는 전체 아키텍처입니다.

```
                 AUTO SLAM MANAGER
                        |
          +-------------+-------------+
          |             |             |
          v             v             v
    Sensor Manager  SLAM Selector  Health Monitor
          |             |             |
          +-------------+-------------+
                        |
                        v
                 Sensor Drivers
                        |
          +-------------+-------------+
          |             |             |
          v             v             v
        LiDAR          IMU          Encoder
          |             |             |
          |             v             |
          |       Robot Localization  |
          |             |             |
          +-------------+-------------+
                        |
                        v
                   SLAM Engine
                        |
                +-------+-------+
                |               |
                v               v
             Map Data       Pose Graph
                |               |
                +-------+-------+
                        |
                        v
                 Map Evaluator
                        |
                +-------+-------+
                |               |
                v               v
          Map Database    Quality Report
                |
                v
             Nav2 Stack
                |
                v
          Frontier Explorer
                |
                v
             UGV Motion
```

이 아키텍처에서 가장 중요한 것은 Auto SLAM Manager가 모든 알고리즘을 직접 계산하지 않는다는 것입니다.

각각의 전문 노드가 자신의 역할을 수행하고, Manager는 이들을 조정합니다.

이것이 유지보수와 확장에 유리한 구조입니다.

# **10. Auto SLAM 구현 방법: 실제 개발 단계**

이제 실제로 코드를 만든다고 가정하겠습니다.

개발을 크게 6단계로 나누는 것을 권장합니다.

## **10.1 1단계: 기본 SLAM 구현**

처음부터 Auto SLAM을 만들면 안 됩니다.

먼저 기본 SLAM이 안정적으로 작동해야 합니다.

권장 구성은 다음과 같습니다.

| 구성 요소         | 구현                 |
| ------------- | ------------------ |
| OS            | Ubuntu             |
| Middleware    | ROS 2              |
| SLAM          | SLAM Toolbox       |
| Sensor        | 2D LiDAR           |
| Odometry      | Wheel Encoder      |
| Sensor Fusion | robot_localization |
| Visualization | RViz2              |

우선 기본적인 매핑을 구현하고 다음 사항을 확인해야 합니다.

- `/scan`이 정상적으로 발행되는가?
- `/odom`이 정상적으로 발행되는가?
- TF가 올바르게 연결되는가?
- SLAM Toolbox가 정상적으로 지도를 생성하는가?
- 지도 저장과 불러오기가 가능한가?

## **10.2 2단계: Sensor Manager 구현**

ROS 2 Python 노드로 개발할 수 있습니다.

예를 들어 다음과 같은 패키지를 만듭니다.

```
auto_slam/
├── auto_slam/
│   ├── sensor_manager.py
│   ├── slam_selector.py
│   ├── slam_manager.py
│   ├── health_monitor.py
│   ├── map_evaluator.py
│   └── recovery_manager.py
│
├── config/
│   ├── sensors.yaml
│   ├── slam_toolbox.yaml
│   └── thresholds.yaml
│
├── launch/
│   └── auto_slam.launch.py
│
├── package.xml
└── setup.py
```

Sensor Manager는 ROS 2의 Topic 정보를 확인하고 센서 상태를 검사합니다.

개념적으로는 다음과 같습니다.

```
def check_sensor_health():    if not lidar_connected():        return "LIDAR_ERROR"    if not imu_connected():        return "IMU_ERROR"    if not odometry_connected():        return "ODOMETRY_ERROR"    return "READY"
```

실제 구현에서는 단순히 토픽의 존재 여부만 확인하지 않고, 메시지 수신 시간, 주기, Timestamp, 데이터 유효성까지 검사해야 합니다.

## **10.3 3단계: SLAM Selector 구현**

센서 구성을 기반으로 알고리즘을 선택합니다.

```
def select_slam(sensor_profile):    if sensor_profile.has_2d_lidar:        return "slam_toolbox"    elif sensor_profile.has_rgbd:        return "rtabmap"    elif sensor_profile.has_stereo_camera:        return "orb_slam3"    else:        return "UNSUPPORTED"
```

이것은 기본적인 예시입니다.

실제 Auto SLAM에서는 센서 종류뿐 아니라 다음 조건도 함께 평가해야 합니다.

- 센서의 실제 측정 주기
- 센서 데이터 품질
- CPU 및 메모리 사용량
- IMU 및 Odometry 사용 가능 여부
- 알고리즘의 환경 적합성

또한 여러 센서가 동시에 존재하면 우선순위와 호환성에 따라 구성을 선택해야 합니다.

## **10.4 4단계: SLAM Manager 구현**

Manager는 Launch System을 이용해 SLAM 알고리즘을 실행합니다.

예를 들어 다음과 같습니다.

```
Sensor Manager
      |
      v
Sensor Status = READY
      |
      v
SLAM Selector
      |
      v
Algorithm = SLAM Toolbox
      |
      v
Launch SLAM
      |
      v
Monitor SLAM Status
      |
      v
Mapping Completed
```

여기서 중요한 것은 단순히 프로세스를 실행하는 것만이 아닙니다.

SLAM 노드가 실행되었더라도 실제로 `/map`이 발행되지 않거나, 로봇 위치 추정이 실패할 수 있습니다.

따라서 실행 상태와 실제 기능 상태를 구분해야 합니다.

## **10.5 5단계: Map Evaluator 구현**

지도 품질을 평가하는 노드입니다.

예를 들어 Occupancy Grid를 분석해 다음과 같은 값을 계산할 수 있습니다.

```
def evaluate_map(grid):    total = len(grid.data)    known = sum(        1 for cell in grid.data        if cell >= 0    )    unknown = total - known    coverage = known / total    return {        "coverage": coverage,        "unknown_ratio": unknown / total    }
```

이 코드는 기본적인 커버리지 계산 예시입니다.

실제 시스템에서는 지도 바깥의 미관측 공간까지 무작정 포함하지 않도록 탐색 영역을 정의해야 합니다.

또한 커버리지가 높다고 지도 품질이 반드시 좋은 것은 아닙니다.

따라서 다음 평가를 추가해야 합니다.

- 벽 구조의 연속성
- 비정상적인 중복 벽
- 지도 내 빈 공간의 일관성
- Loop Closure 성공 여부
- 로봇의 위치 추정 안정성

## **10.6 6단계: Autonomous Exploration 연동**

마지막으로 Nav2를 연결합니다.

이 단계에서는 로봇이 스스로 이동하면서 지도를 완성합니다.

```
       SLAM Mapping
             |
             v
       Occupancy Grid
             |
             v
      Frontier Detector
             |
             v
       Goal Selection
             |
             v
            Nav2
             |
             v
         UGV Motion
             |
             v
       New Sensor Data
             |
             +--------> SLAM Mapping
```

이렇게 하면 로봇이 이동하고, 지도를 만들고, 새로운 탐색 지점을 찾는 과정을 반복할 수 있습니다.

# **11. Auto SLAM의 핵심 알고리즘: 자동화 로직**

앞에서 설명한 6단계는 개발 순서입니다.

그런데 실제 Auto SLAM을 완성하려면 이 모든 기능을 하나의 자동화 프로세스로 연결해야 합니다.

이 부분이 시스템 설계에서 가장 중요합니다.

## **11.1 Auto SLAM State Machine**

Auto SLAM Manager는 현재 시스템이 어떤 상태인지 알고 있어야 합니다.

이를 위해 State Machine을 구현하는 것을 권장합니다.

## **Auto SLAM 상태 머신**

**INITIALIZING**

시스템 초기화

**SENSOR_CHECK**

센서 연결 및 데이터 검사

**CONFIGURATION**

SLAM 선택 및 파라미터 설정

**MAPPING**

지도 생성 및 위치 추정

**EVALUATION**

지도 품질 평가

**COMPLETED**

지도 저장 및 결과 보고

**ERROR / RECOVERY**

센서 오류, 위치 추정 실패, SLAM 프로세스 종료 등이 발생하면 안전 상태로 전환하고 원인을 진단합니다.

중요한 점은 모든 오류를 자동 재시작으로 해결하려고 하면 안 된다는 것입니다.

예를 들어 LiDAR 연결이 끊어진 경우 SLAM을 재시작하는 것만으로 문제가 해결되지 않습니다.

오류 유형에 따라 대응 방법이 달라야 합니다.

| 오류              | 대응                |
| --------------- | ----------------- |
| LiDAR 연결 해제     | SLAM 중단, 연결 복구 대기 |
| IMU 데이터 지연      | 센서 상태 재검사         |
| Odometry 이상     | 로봇 정지, 운동 추정 점검   |
| SLAM 프로세스 종료    | 로그 분석 후 재시작       |
| Tracking Lost   | 정지 후 재위치 추정 시도    |
| Loop Closure 실패 | 지도 신뢰도 저하 표시      |
| 지도 품질 저하        | 파라미터 조정 또는 재매핑    |

## **11.2 자동 파라미터 최적화 원리**

이 부분은 Auto SLAM을 연구 프로젝트로 발전시키기 좋은 분야입니다.

예를 들어 SLAM Toolbox의 파라미터를 자동으로 조정한다고 가정하겠습니다.

먼저 평가 함수가 필요합니다.

\\[ J(\theta)= w_1E\_{\text{trajectory}} +w_2E\_{\text{map}} +w_3E\_{\text{runtime}} \\]

여기서

- \\(\theta\\): SLAM 파라미터 집합
- \\(E\_{\text{trajectory}}\\): 궤적 오차
- \\(E\_{\text{map}}\\): 지도 품질 오차
- \\(E\_{\text{runtime}}\\): 연산 시간
- \\(w_1,w_2,w_3\\): 각 항목의 가중치

목표는 다음과 같습니다.

\\[ \theta^\*=\arg\min\_{\theta}J(\theta) \\]

즉, 지도 품질은 높이고 궤적 오차와 연산 비용은 낮추는 파라미터를 찾는 것입니다.

### **최적화 방법**

| 방법                     | 원리                     | 특징                |
| ---------------------- | ---------------------- | ----------------- |
| Grid Search            | 정해진 조합을 모두 실험          | 단순하지만 계산량이 큼      |
| Random Search          | 무작위로 설정을 선택            | 구현이 쉬움            |
| Bayesian Optimization  | 이전 실험 결과를 이용해 다음 실험 선택 | 실험 횟수를 줄이는 데 유리   |
| Genetic Algorithm      | 여러 설정을 교배하고 변이시켜 개선    | 복잡한 탐색에 활용 가능     |
| Reinforcement Learning | 행동과 보상을 통해 정책 학습       | 환경 변화에 대응하는 연구 가능 |

처음에는 Grid Search나 Random Search부터 시작하는 것을 추천합니다.

Bayesian Optimization은 이후 성능을 개선할 때 도입하면 됩니다.

단, 모든 파라미터를 무작정 최적화하는 것은 좋지 않습니다.

센서가 불량하거나 TF가 잘못된 상태에서 파라미터만 조정하면 잘못된 결과를 최적화하게 됩니다.

따라서 반드시 다음 순서로 진행해야 합니다.

1. 센서 정상 여부 확인
2. TF 및 시간 동기화 확인
3. 기본 파라미터 적용
4. 통제된 환경에서 실험
5. 결과 측정
6. 파라미터 변경
7. 이전 결과와 비교

## **11.3 자동 탐색과 SLAM을 결합할 때의 원리**

자율 탐색까지 구현한다면 Frontier Selection 알고리즘도 필요합니다.

Frontier 후보가 여러 개 있을 때 단순히 가까운 곳만 선택하면 탐색 효율이 떨어질 수 있습니다.

따라서 다음과 같은 평가 함수를 사용할 수 있습니다.

\\[ S(g)= \alpha I(g) -\beta D(g) -\gamma R(g) \\]

- \\(I(g)\\): 해당 목표로 이동했을 때 기대되는 정보 획득량
- \\(D(g)\\): 목표까지의 이동 거리
- \\(R(g)\\): 이동 위험도
- \\(\alpha,\beta,\gamma\\): 각 항목의 가중치

점수가 높은 Frontier를 선택합니다.

예를 들어 다음 두 가지 후보가 있다고 가정하겠습니다.

| 항목     | Frontier A | Frontier B |
| ------ | ---------- | ---------- |
| 예상 정보량 | 80         | 50         |
| 이동 거리  | 2m         | 1m         |
| 위험도    | 낮음         | 낮음         |

A가 더 멀더라도 더 많은 미탐색 공간을 발견할 가능성이 있다면 A를 선택할 수 있습니다.

실제로는 로봇의 운동 가능 영역, 장애물, Nav2의 경로 계획 결과도 함께 고려해야 합니다.

# **12. 실제 UGV에 적용하는 방법**

이제 이론을 실제 프로젝트에 연결하겠습니다.

현재 프로젝트에서 사용해 온 ROS 2 환경과 UGV 구조를 기준으로 설명하겠습니다.

## **12.1 권장 하드웨어 구성**

현재 확보한 장비와 계획 중인 장비를 구분해야 합니다.

| 구성 요소               | 현재 프로젝트 상태    | 역할             |
| ------------------- | ------------- | -------------- |
| Raspberry Pi 4 4GB  | 보유            | 저수준 제어 및 센서 관리 |
| Intel C920          | 보유            | RGB 영상         |
| Raspberry Pi Camera | 보유            | 로봇팔 시점 영상      |
| Ultrasonic          | 보유            | 근거리 장애물 측정     |
| 360° LiDAR          | 도입 계획         | SLAM용 거리 측정    |
| IMU                 | 추가 검토 필요      | 자세 및 각속도       |
| Wheel Encoder       | 구동계에 맞춰 준비 필요 | Odometry       |
| 구동 모터               | 미확보 상태로 기록    | 로봇 이동          |

여기서 중요한 기술적 판단이 있습니다.

**현재 구성만으로는 신뢰할 수 있는 일반적인 2D LiDAR SLAM을 구현하기 어렵습니다.**

C920은 RGB 카메라이므로 일반적인 2D LiDAR처럼 직접적인 거리 스캔 데이터를 제공하지 않습니다.

초음파 센서 역시 측정 방향과 개수가 제한적이어서 일반적인 2D SLAM의 주 센서로 사용하기 어렵습니다.

따라서 2D LiDAR를 먼저 확보하는 것이 좋습니다.

특히 기존에 검토하셨던 WitMotion D6 TOF LiDAR는 실제 제품의 출력 프로토콜, 측정 방식, ROS 2 드라이버 지원 여부를 먼저 검증해야 합니다.

광고에 기재된 360도 회전이나 측정 주기만으로 SLAM 적합성을 판단하면 안 됩니다.

## **12.2 권장 소프트웨어 구성**

## **UGV Auto SLAM Software Stack**

**ROS 2 Auto SLAM Manager**

시스템 전체 제어 및 상태 관리

**Sensor Manager**

센서 관리

**Health Monitor**

상태 검사

**SLAM Selector**

알고리즘 선택

**Map Evaluator**

지도 평가

**SLAM Toolbox / RTAB-Map**

환경에 따라 선택되는 SLAM Engine

**Robot Localization + TF2**

Odometry 및 좌표계 관리

**Nav2 + Frontier Exploration**

자율 탐색 및 이동

개발 순서는 다음을 추천합니다.

| 순서 | 구현 항목                  | 중요도   |
| -- | ---------------------- | ----- |
| 1  | LiDAR 드라이버 및 `/scan`   | 필수    |
| 2  | Encoder Odometry       | 필수    |
| 3  | IMU 및 Sensor Fusion    | 권장    |
| 4  | TF2 및 URDF             | 필수    |
| 5  | SLAM Toolbox           | 필수    |
| 6  | Auto SLAM Manager      | 핵심    |
| 7  | Map Evaluator          | 핵심    |
| 8  | Nav2                   | 자율주행  |
| 9  | Frontier Exploration   | 자율 탐색 |
| 10 | Parameter Optimization | 고급 연구 |

## **12.3 ROS 2 패키지 설계**

현재 사용하고 계신 ROS 2 패키지 중심 개발 방식에 맞춰 다음과 같이 구성할 수 있습니다.

```
robot_ws/src/
│
├── robot_interfaces/
│
├── sensor_manager/
│   ├── sensor_manager_node.py
│   └── sensor_health.py
│
├── state_estimation/
│   ├── ekf.yaml
│   └── robot_localization
│
├── auto_slam/
│   ├── slam_manager.py
│   ├── slam_selector.py
│   ├── health_monitor.py
│   ├── map_evaluator.py
│   ├── parameter_optimizer.py
│   └── recovery_manager.py
│
├── exploration/
│   ├── frontier_detector.py
│   └── goal_selector.py
│
├── bringup/
│   ├── auto_slam.launch.py
│   └── mapping.launch.py
│
└── robot_description/
    ├── urdf/
    └── config/
```

각 패키지의 역할을 명확하게 분리하는 것이 중요합니다.

특히 SLAM Manager가 직접 지도 데이터를 처리하거나 센서 드라이버를 구현하는 방식은 권장하지 않습니다.

각 노드는 하나의 역할에 집중하고 Manager는 상태와 실행 흐름을 관리하도록 설계합니다.

# **13. 반드시 참고해야 하는 논문**

이제 앞에서 설명한 이론을 실제 논문과 연결하겠습니다.

다음은 SLAM을 체계적으로 공부하기 위한 핵심 논문들입니다.

[Durrant Whyte - Bailey - SLAM Tutorial I PDF | PDF | Areas Of Computer Science | Cognitive Science](https://images.openai.com/static-rsc-4/XN6Yvs_0pTihpoBCnPDi3ffaYQn6PrnLUd6iKM6rn27fTHj-uma6L0rwdLtLbPLMEwU6PoWYFxMRuoHp1GFhfkkFkleMBBNSdjKmuOmF4EiCZtffcOiYmWEW5-hty7M0wocHTj2P57sxV5MeKTLQf_MG93M2OoHubgojbTXq-30?purpose=inline)

**1. SLAM의 기본 이론**

Durrant-Whyte & Bailey (2006)

*Simultaneous Localisation and Mapping: Part I – The Essential Algorithms*

- Bayesian SLAM
- EKF-SLAM
- FastSLAM
- Probabilistic Estimation

[논문 원문 PDF](https://people.eecs.berkeley.edu/~pabbeel/cs287-fa09/readings/Durrant-Whyte_Bailey_SLAM-tutorial-I.pdf?utm_source=chatgpt.com#page=1)

[The State of Art History Contemporary Art Terry Smith | PDF | Art History | Realism (Arts)](https://images.openai.com/static-rsc-4/nWcgsg8wuHONBc1Um2kmM7j1RXY6HumCje-X4zyd6bj9e-bGhDWH1dwp-ZnzcJbt1V5v-MqWOHrtJY261E2oklL_Q0WbKfyd8CbksHfZu3TRwNCO-a1PDu7W-xWsm6P1n_v9N5XBZfTdsGjmJ0zfQsSxnAT5Dk9milt-53jyFo4?purpose=inline)

**2. SLAM의 발전과 주요 난제**

Bailey & Durrant-Whyte (2006)

*Simultaneous Localisation and Mapping: Part II – State of the Art*

- Computational Complexity
- Data Association
- Loop Closure
- Environment Representation

[논문 원문 PDF](https://www.cic.ipn.mx/~pescamilla/Sensor_Fusion/papers/Durrant-Whyte2006b.pdf?utm_source=chatgpt.com#page=1)

[Improved techniques for grid mapping with rao blackwellized particle filters 번역 | PDF](https://images.openai.com/static-rsc-4/hRyIreYZBj2kuLqDe5A4GIf80vX3c7NmRoThk3KwgbxQOYgtiL7nk5iF7q8kX3gQKgYms7b_Y-amTFrPQUNjRvsGsDsPDk7k1OMUCr-hGNXamSHLQmN-aPZ2ceH2kc7cLU62ov9h7xpSD0D8Yb0WT1SY3nHUEsYN2JTdRDe5aVs?purpose=inline)

**3. GMapping과 Particle Filter**

Grisetti, Stachniss & Burgard (2007)

*Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters*

- Particle Filter
- Occupancy Grid
- Adaptive Sampling
- Scan Matching

[논문 원문 PDF](https://people.eecs.berkeley.edu/~pabbeel/cs287-fa13/optreadings/GrisettiStachnissBurgard_gMapping_T-RO2006.pdf?utm_source=chatgpt.com#page=1)

[Real-Time Loop Closure in 2D LIDAR SLAM | PDF | Lidar | Applied Mathematics](https://images.openai.com/static-rsc-4/cifb1dI_-GkvruOA0DtN8FrcvnQcHK5PzUiI2gZafIyAt0U7yMIQvtPmcFr-UAZjUYiwL9YRE9cUm7HO71BLvcyGEhekqRrDuY8PNMXVE4KdH2y8isnare0hC3IZJDidOKhOQNCLXXyvncovFb9SG-iEswbIXxXoJCAqQqXLu-M?purpose=inline)

**4. LiDAR SLAM과 Loop Closure**

Hess et al. (2016)

*Real-Time Loop Closure in 2D LIDAR SLAM*

- Submap
- Scan Matching
- Branch-and-Bound
- Pose Graph

[논문 및 연구 소개](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/?utm_source=chatgpt.com)

[Я банан.](https://images.openai.com/static-rsc-4/FwCWfKsoAxmTBJfvWM9cFkcdCHxXr9RbbjAeJezrOcyp2pKbHrqnA7BhWSiUgpXH-AMtG8CT6s-ZfNpfTHW--kR5UHCcaycAJHIov6AMZlzvE2aMALGw8x3ogkD4K-JkRzGhwov-Sl5JTvjpvOqx3H-vUMAOziVmVyCF7LV0joY?purpose=inline)

**5. Visual 및 LiDAR SLAM**

Labbé & Michaud (2019, 온라인 최초 공개 2018)

*RTAB-Map as an Open-Source Lidar and Visual SLAM Library for Large-Scale and Long-Term Online Operation*

- Place Recognition
- Memory Management
- Visual SLAM
- LiDAR SLAM

[논문 원문 및 초록](https://doi.org/10.1002/rob.21831?utm_source=chatgpt.com)

[An Adaptive ORB-SLAM3 System For Outdoor Dynamic E | PDF | Image Segmentation | Matrix (Mathematics)](https://images.openai.com/static-rsc-4/3lzLOTt7lKUb3A3Fium064nRLcutMC1i0T136uxbG1ogqU7lgKgST5kL90e9iMcsf2ckqljlJ--MqPLaEvd-kt1_8Vx_dqnh8wTGZPPXRX6R5ajXCw1yxmCU38RgMTqcuKN4gqnnKF1LNhymUGTGaSpZgU92fS6xZL5gKJg06qE?purpose=inline)

**6. Visual-Inertial SLAM**

Campos et al. (2021)

*ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial, and Multimap SLAM*

- Feature Tracking
- IMU Preintegration
- Bundle Adjustment
- Multi-map
- Relocalization

[IEEE 논문 페이지](https://doi.org/10.1109/TRO.2021.3075644?utm_source=chatgpt.com)

참고로 위 논문들은 SLAM 자체를 다루는 연구입니다. 여기서 설명한 Auto SLAM의 자동화 아키텍처는 이 알고리즘들과 ROS 2 기능을 조합해 설계한 시스템 제안이며, 특정 논문 하나의 구현을 그대로 옮긴 것은 아닙니다.

# **14. Auto SLAM 구현 시 반드시 고려해야 할 연구 문제**

여기서 한 단계 더 나아가겠습니다.

단순히 기존 패키지를 연결하는 것과 연구 수준의 Auto SLAM을 만드는 것은 차이가 있습니다.

연구 프로젝트로 발전시키려면 다음 문제들을 해결해야 합니다.

| 연구 주제                      | 해결해야 할 문제                       | 확장 방향                       |
| -------------------------- | ------------------------------- | --------------------------- |
| Automatic Sensor Selection | 어떤 센서 조합이 적합한가?                 | Sensor Profiling            |
| Adaptive SLAM              | 환경에 따라 알고리즘을 바꿀 수 있는가?          | Dynamic Algorithm Selection |
| Auto Calibration           | 센서 위치와 시간 오차를 자동 보정할 수 있는가?     | Extrinsic Calibration       |
| Adaptive Parameters        | 환경에 따라 파라미터를 조정할 수 있는가?         | Bayesian Optimization       |
| Robust Mapping             | 동적 장애물이 많은 환경에서도 지도를 유지할 수 있는가? | Dynamic SLAM                |
| Autonomous Exploration     | 효율적인 탐색 경로를 스스로 찾을 수 있는가?       | Active SLAM                 |
| Failure Recovery           | 위치 추정에 실패했을 때 복구할 수 있는가?        | Relocalization              |

특히 세 가지를 중요하게 생각하시면 좋겠습니다.

### **① Active SLAM**

일반적인 자율 탐색은 지도를 완성하기 위해 움직입니다.

Active SLAM은 여기서 한 단계 더 나아갑니다.

로봇이 어디로 이동해야 자신의 위치 추정 불확실성까지 줄일 수 있는지 고려합니다.

즉, 단순히 지도를 넓게 만드는 것이 아니라 **지도와 자기 위치를 동시에 개선하는 방향으로 움직이는 기술**입니다.

### **② Adaptive SLAM**

실내 복도와 실외 환경은 다릅니다.

- 실내: 벽과 구조물이 많아 LiDAR Scan Matching에 유리할 수 있음
- 실외: 구조물이 적거나 반복적인 환경에서 위치 추정이 어려울 수 있음
- 동적 환경: 사람과 차량 때문에 정적인 지도 작성이 어려울 수 있음

Adaptive SLAM은 환경을 분석하고 적합한 설정이나 알고리즘을 선택하는 연구 방향입니다.

### **③ SLAM Failure Detection & Recovery**

SLAM이 정상적으로 작동하지 않을 때 스스로 문제를 감지하고 복구하는 기술입니다.

예를 들어:

1. Scan Matching 실패 감지
2. 위치 추정 신뢰도 하락 감지
3. 로봇 정지
4. IMU 및 Odometry 기반 단기 추정
5. 기존 지도에서 Relocalization 시도
6. 복구 성공 시 매핑 재개

이러한 복구 기능은 실제 UGV에서 매우 중요합니다.

# **15. 최종 구현 계획 및 우선순위**

현재 단계에서 가장 합리적인 개발 전략을 정리하겠습니다.

## **추천 개발 계획**

**Phase 1. Basic SLAM**

최우선

- 2D LiDAR 데이터 수신
- Wheel Odometry 구현
- TF2 구성
- SLAM Toolbox 실행
- 지도 생성 및 저장

  완료 기준: 실제 UGV가 이동하면서 일관성 있는 2D 지도를 생성

**Phase 2. Auto SLAM Manager**

- Sensor Manager
- SLAM Selector
- Health Monitor
- Launch 자동화

  완료 기준: 전원 투입 후 센서 검사부터 SLAM 실행까지 자동화

**Phase 3. Intelligent Mapping**

- Map Evaluator
- Loop Closure 모니터링
- Parameter Optimization
- Failure Recovery

  완료 기준: 지도 품질을 자동 평가하고 실패 원인을 진단

**Phase 4. Autonomous Exploration**

- Nav2 연동
- Frontier Detection
- Goal Selection
- Active SLAM

  완료 기준: 사람이 조작하지 않아도 탐색 영역을 확장

## **16. 반드시 이해하고 넘어가야 할 핵심 개념**

지금까지 배운 내용을 압축하면 다음과 같습니다.

| 개념                   | 핵심 역할                     |
| -------------------- | ------------------------- |
| Odometry             | 로봇의 이동량 추정                |
| Bayesian Filter      | 불확실성을 고려한 상태 추정           |
| EKF                  | 비선형 시스템의 확률적 상태 추정        |
| Particle Filter      | 여러 위치 가설을 이용한 추정          |
| FastSLAM             | Particle 기반 SLAM          |
| Scan Matching        | 센서 관측 사이의 기하학적 대응         |
| Pose Graph           | 위치와 이동 관계를 그래프로 표현        |
| Loop Closure         | 과거 방문 장소를 재인식하여 오차 보정     |
| Bundle Adjustment    | 카메라 관측과 3D 지도점을 공동 최적화    |
| Sensor Fusion        | 여러 센서 정보를 결합              |
| Frontier Exploration | 미탐색 영역을 찾아 이동             |
| Active SLAM          | 위치 추정과 지도 품질을 고려해 탐색      |
| Auto SLAM            | SLAM의 설정, 실행, 평가, 복구를 자동화 |

# **17. 학습을 실제 구현으로 연결하기**

제 판단으로는 지금 단계에서 ORB-SLAM3나 복잡한 3D SLAM부터 구현할 필요는 없습니다.

우선 2D LiDAR SLAM을 직접 실행하고 내부 구조를 분석하는 것이 좋습니다.

그 이유는 SLAM의 핵심인 Odometry, Scan Matching, Pose Graph, Loop Closure를 시각적으로 확인하기 좋기 때문입니다.

추천 학습 순서는 다음과 같습니다.

1. **SLAM 기본 수학:** Bayesian Filter, EKF, Particle Filter
2. **2D LiDAR SLAM:** Scan Matching, Occupancy Grid
3. **Graph-based SLAM:** Pose Graph, Loop Closure
4. **ROS 2 구현:** SLAM Toolbox의 노드와 토픽 분석
5. **Auto SLAM:** Sensor Manager와 SLAM Manager 개발
6. **자율 탐색:** Nav2와 Frontier Exploration
7. **고급 연구:** Active SLAM과 Adaptive SLAM

# **Frontier Exploration 기반 Auto SLAM 전체 시스템 설계 및 구현 계획**

올려주신 두 장의 아키텍처를 확인했습니다.

이번 프로젝트는 단순한 SLAM 구현이 아니라 다음 세 가지 시스템을 결합하는 프로젝트로 설계하는 것이 적절합니다.

1. **Autonomous SLAM:** 로봇이 이동하면서 자신의 위치와 지도를 동시에 추정합니다.
2. **Frontier-based Exploration:** 현재 지도에서 미탐색 영역을 찾아 Nav2에 이동 목표를 전달합니다.
3. **VLA 기반 작업 수행:** 탐색과 주행을 통해 작업 대상에 접근한 후 물체를 인식하고 파지합니다.

제가 권장하는 전체 개발 방향은 다음과 같습니다.

## **최종 프로젝트 목표**

# **Autonomous Exploration + Manipulation**

환경 인식 → 지도 작성 → 자율 탐색 → 목표 접근 → 물체 인식 → VLA 판단 → 파지 → 결과 검증

**핵심 시스템**

- Isaac Sim 기반 가상 환경
- ROS 2 기반 센서 및 제어 통신
- Cartographer 기반 SLAM
- Frontier Exploration 기반 자율 탐색
- Nav2 기반 경로 계획 및 주행
- VLA 기반 물체 파지
- 자동 평가 및 실험 데이터 기록

먼저 중요한 설계 판단이 있습니다.

**Frontier Exploration과 VLA의 Re-observe Loop는 서로 다른 목적을 가진 반복 구조입니다.**

- Frontier Loop: 아직 탐색하지 않은 공간을 찾아 로봇을 이동시킵니다.
- Re-observe Loop: 이미 접근한 작업 대상의 인식 결과를 다시 확인하고 파지 행동을 개선합니다.

두 루프를 분리해서 설계해야 시스템이 복잡해지지 않습니다.

또한 현재 이미지에서 빨간 점선으로 표시된 부분은 아직 구현되지 않은 기능이고, 초록색은 존재하는 구성요소, 주황색은 설정 파일 또는 일부 구현이 있는 구성요소로 이해했습니다. 이 상태를 기준으로 설계를 진행하겠습니다.

# **1. 먼저 확정할 전체 아키텍처**

현재 구성에 맞춰 시스템을 5개 계층으로 분리하겠습니다.

## **전체 시스템 아키텍처**

**Layer 1. Simulation & Environment**

Isaac Sim · Scene · Robot · Sensor Simulation

- 환경 배치
- 로봇 모델
- LiDAR / Camera / IMU

**Layer 2. ROS 2 Interface & State Estimation**

ros_io · Odometry · TF2 · Sensor Data

- `/scan`
- `/odom`
- `/tf`
- `/camera`

**Layer 3. SLAM & Autonomous Exploration**

Cartographer · Map · Frontier Detector · Goal Selector

- 위치 추정
- 지도 생성
- 미탐색 영역 검출
- 탐색 목표 선정

**Layer 4. Navigation & Mission**

Nav2 · Mission Manager · Obstacle Avoidance

- 경로 계획
- 장애물 회피
- 목표 도달 판정
- 작업 미션 관리

**Layer 5. Perception & Manipulation**

Tag · ROI · VLM · VLA · IK · cuMotion

- 물체 인식
- 작업 가능성 판단
- 행동 선택
- 파지 및 검증

전체 계층을 관리하는 상위 시스템: Mission Manager / Auto SLAM Manager / Health Monitor

여기서 SLAM과 Frontier Exploration은 같은 계층에서 협력하지만 역할은 명확하게 다릅니다.

| 시스템               | 핵심 질문                      |
| ----------------- | -------------------------- |
| SLAM              | 로봇은 어디에 있으며 환경은 어떻게 생겼는가?  |
| Frontier Detector | 아직 지도가 없는 영역은 어디인가?        |
| Goal Selector     | 다음에는 어디로 이동하는 것이 좋은가?      |
| Nav2              | 해당 위치까지 어떻게 안전하게 이동할 것인가?  |
| Mission Manager   | 탐색을 계속할 것인가, 작업을 수행할 것인가?  |
| VLA               | 현재 상황에서 어떤 작업 행동을 수행할 것인가? |

이 구분을 기반으로 세부 구조를 설계하겠습니다.

# **2. 실제 실행되는 데이터 흐름**

우선 두 번째 이미지에 있는 구조를 기준으로 살펴보겠습니다.

[# 01 The Classical Path: Getting SLAM Mapping and Autonomous Exploration Working from Scratch | by Runfeng Ling | Mar, 2026 | Medium](https://images.openai.com/static-rsc-4/X7mBT4P4bz5ax0TUVQCNU0IKqMkhuQcJZW807Uwmw96OgLP39Iu_QzNmCL9ocpNJIYBT4t0id9BYWDl3uVLLeTF_kOMX2OnVHQ-AzhMdP9-OeoVC9kqhT1DvAzfz1Rs4RZJ7hcTv8WfmvSgodmZGX5Zw7HGF34qs5x7b-6a1ScE?purpose=inline)

[medium.com](https://medium.com/%40qq693180059lrf/01-the-classical-path-getting-slam-mapping-and-autonomous-exploration-working-from-scratch-b9441cb13c8f?utm_source=chatgpt.com)

현재 이미지의 구조는 다음과 같습니다.

```
Isaac Sim
    |
    | /scan
    | /odom
    | /tf
    v
Cartographer
    |
    | /map
    | map -> odom
    v
Frontier Exploration
    |
    | NavigateToPose Goal
    v
Nav2
    |
    | /cmd_vel
    v
diff_drive_controller
    |
    | Wheel Velocity
    v
Isaac Sim
```

이것이 전체 시스템의 핵심 순환 구조입니다.

단, 실제 구현에서는 몇 가지 연결 조건을 추가해야 합니다.

## **2.1 Isaac Sim → ROS 2**

Isaac Sim은 가상 환경을 구성하고 로봇의 물리적인 움직임을 시뮬레이션합니다.

로봇이 움직이면 센서 데이터가 생성됩니다.

| 토픽                  | 메시지 타입                  | 용도       |
| ------------------- | ----------------------- | -------- |
| `/scan`             | `sensor_msgs/LaserScan` | 2D LiDAR |
| `/odom`             | `nav_msgs/Odometry`     | 로봇 이동량   |
| `/tf`               | `tf2_msgs/TFMessage`    | 좌표계 관계   |
| `/imu/data`         | `sensor_msgs/Imu`       | IMU      |
| `/camera/image_raw` | `sensor_msgs/Image`     | 카메라      |

여기서 `sim/ros_io.py`는 단순한 데이터 전달 파일이 아니라, Isaac Sim과 ROS 2 사이의 인터페이스 역할을 해야 합니다.

중요한 것은 다음 네 가지입니다.

1. 센서 데이터의 Timestamp
2. Frame ID
3. 좌표축 방향
4. 단위 일치

특히 Isaac Sim의 좌표계와 ROS REP-103 좌표계가 일치하는지 검증해야 합니다.

예를 들어 ROS에서 일반적으로 사용하는 본체 좌표계는 다음과 같습니다.

- X: 전방
- Y: 좌측
- Z: 위쪽

좌표계가 잘못 연결되면 LiDAR가 오른쪽을 바라보는데 ROS에서는 왼쪽을 바라보는 문제가 생길 수 있습니다.

## **2.2 Cartographer → Map**

Cartographer는 `/scan`과 Odometry 및 TF 정보를 이용해 SLAM을 수행합니다.

출력은 크게 두 가지입니다.

**첫 번째: 지도**

```
/map
nav_msgs/OccupancyGrid
```

**두 번째: 위치 보정**

```
map -> odom
```

이 두 가지가 Nav2와 Frontier Exploration의 핵심 입력입니다.

여기서 반드시 짚고 넘어갈 부분이 있습니다.

Cartographer의 내부 지도 표현은 Submap 기반입니다. 따라서 `/map` OccupancyGrid를 얻으려면 설정에 따라 `cartographer_occupancy_grid_node`를 별도로 실행해야 합니다.

즉, Cartographer 노드가 실행된다고 해서 반드시 Nav2가 사용할 `/map`이 바로 생성되는 것은 아닙니다.

또한 Cartographer의 2D 설정에서 Odometry 입력을 사용하는 경우 `use_odometry` 등의 설정과 실제 토픽 및 TF 구조가 맞아야 합니다.

## **2.3 Frontier Exploration → Nav2**

이 부분이 이번 프로젝트의 핵심 개발 대상입니다.

Frontier Exploration 노드는 다음 정보를 입력으로 받습니다.

```
/map
/odom
/tf
```

그리고 탐색 목표를 계산합니다.

결과는 Nav2의 Action으로 전달합니다.

```
/navigate_to_pose
```

여기서 중요한 점은 Frontier 노드가 직접 모터를 제어하지 않는다는 것입니다.

Frontier 노드는 목적지만 결정합니다.

실제 경로 계산과 장애물 회피는 Nav2가 수행합니다.

## **2.4 Nav2 → diff_drive_controller**

Nav2는 목적지까지 이동하기 위한 속도 명령을 계산합니다.

```
/cmd_vel
```

이를 받아 실제 바퀴 속도로 변환하는 것이 `diff_drive_controller`입니다.

예를 들어 선속도와 각속도를 받는다면 다음과 같습니다.

\\[ v_R=v+\frac{b}{2}\omega \\]

\\[ v_L=v-\frac{b}{2}\omega \\]

- \\(v\\): 선속도
- \\(\omega\\): 각속도
- \\(b\\): 좌우 바퀴 간 거리
- \\(v_R,v_L\\): 오른쪽과 왼쪽 바퀴 속도

이렇게 계산된 값이 Isaac Sim의 구동계로 전달됩니다.

여기서 현재 이미지의 `/cmd_vel`과 `diff_drive_controller` 사이에는 ROS 2 Control의 인터페이스 및 명령 토픽 이름을 정확히 맞추는 작업이 필요합니다.

특히 ROS 2 배포판과 `diff_drive_controller` 버전에 따라 기본 명령 토픽이 달라질 수 있으므로 실제 토픽을 확인해야 합니다.

# **3. Frontier Exploration의 작동 원리**

이제 Frontier Exploration의 내부 원리를 이해하겠습니다.

이 부분은 반드시 알고리즘 수준까지 이해하고 구현해야 합니다. 단순히 지도에서 빈 공간을 찾는 기능이 아니기 때문입니다.

## **3.1 Frontier란 무엇인가?**

Frontier는 현재 알고 있는 공간과 아직 알지 못하는 공간이 만나는 경계입니다.

이 개념은 Brian Yamauchi의 1997년 논문에서 제안되었습니다.

**논문: A Frontier-Based Approach for Autonomous Exploration (1997)**

Yamauchi는 Frontier를 열린 공간과 미탐색 공간의 경계로 정의하고, 이 경계로 로봇을 이동시키면 새로운 환경 정보를 획득할 수 있다고 설명했습니다.

실제 사무실 환경에서 가구, 복도, 장애물이 있는 상황에서도 탐색을 수행한 연구입니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://www.cs.cmu.edu\&sz=32)

CMU School of Computer Science+1



[Optimal Frontier-Based Autonomous Exploration in Unconstructed Environment Using RGB-D Sensor](https://images.openai.com/static-rsc-4/Nzdj8r3tepFt5brmGN6pf3UBtVpFKuT6BRoDwM7VQfTPUqnqk8mb0K-kAqtgA-8fKBVYATqY_sJqdP1sULdrfh6Ri9boDCQJrcpgRNGzCZ9G_w-45Sd1qfjNjmDmWMvWuvN2BzjGHr75sCJ0hqDvFxCbWBiGvBTs88NbG0zdtJQ?purpose=inline)

[mdpi.com](https://www.mdpi.com/1424-8220/20/22/6507?utm_source=chatgpt.com)

Occupancy Grid Map을 먼저 이해해야 합니다.

지도는 일반적으로 다음 세 가지 상태로 표현됩니다.

| 값   | 의미       | 시각적 표현    |
| --- | -------- | --------- |
| -1  | Unknown  | 회색 또는 미탐색 |
| 0   | Free     | 흰색        |
| 100 | Occupied | 검은색       |

예를 들어 다음과 같은 지도 일부가 있다고 가정하겠습니다.

```
? ? ? ? ? ? ? ?
? ? ? ? ? ? ? ?
? ? F F F ? ? ?
? ? F F F ? ? ?
? ? F F F ? ? ?
? ? ? ? ? ? ? ?
? ? ? ? ? ? ? ?
```

- `F`: 로봇이 이미 관측한 빈 공간
- `?`: 아직 관측하지 않은 공간

여기서 F와 ?가 만나는 부분이 Frontier입니다.

```
? ? ? ? ? ? ? ?
? ? ? ? ? ? ? ?
? ? F F F * ? ?
? ? F F F * ? ?
? ? F F F * ? ?
? ? ? ? ? ? ? ?
? ? ? ? ? ? ? ?
```

`*`가 Frontier에 해당합니다.

로봇은 이 경계로 이동합니다.

그러면 LiDAR가 새로운 영역을 관측하고 지도에 새로운 Free와 Occupied 셀이 추가됩니다.

이후 새로운 Frontier가 만들어집니다.

이것이 Frontier Exploration의 기본 반복 구조입니다.

## **3.2 Frontier Detection의 수학적 원리**

Occupancy Grid에서 Frontier를 찾는 방법을 정의하겠습니다.

현재 지도에서 어떤 셀을 \\(c\\)라고 하겠습니다.

이 셀이 Frontier가 되려면 다음 조건을 만족해야 합니다.

\\[ Frontier(c)= \begin{cases} 1 & \text{if } c \text{ is free and has unknown neighbor}\\\ 0 & \text{otherwise} \end{cases} \\]

즉,

1. 현재 셀은 Free여야 합니다.
2. 주변 셀 중 적어도 하나가 Unknown이어야 합니다.

조금 더 구체적으로 표현하면 다음과 같습니다.

\\[ c\in F \iff M(c)=0 \land \exists n\in N(c):M(n)=-1 \\]

- \\(M(c)\\): 현재 셀의 Occupancy 값
- \\(N(c)\\): 주변 셀 집합
- \\(F\\): Frontier 셀 집합

주변 셀은 4방향 또는 8방향으로 검사할 수 있습니다.

**4-Connected**

상하좌우 4개 이웃 검사

**8-Connected**

대각선까지 포함한 8개 이웃 검사

4방향은 단순하고 보수적인 연결 판정에 유리하고, 8방향은 대각선으로 연결된 경계를 찾는 데 유리합니다.

초기 구현에서는 8방향을 사용하되, 대각선으로만 연결된 장애물 사이를 통과 가능한 것으로 오판하지 않도록 Nav2 Costmap으로 별도 검증하는 것이 좋습니다.

## **3.3 Frontier Clustering**

Frontier를 검출했다고 해서 모든 셀을 개별 목적지로 보내면 안 됩니다.

예를 들어 하나의 문 앞에 Frontier 셀이 50개 있다고 가정하겠습니다.

이것을 50개의 서로 다른 탐색 목표로 취급하면 비효율적입니다.

따라서 서로 인접한 Frontier 셀을 하나의 그룹으로 묶어야 합니다.

이 작업을 Frontier Clustering이라고 합니다.

[Optimal Frontier-Based Autonomous Exploration in Unconstructed Environment Using RGB-D Sensor](https://images.openai.com/static-rsc-4/C_G8B6JPHPSFF6rrm7ybudZRk43afadcLpwhD8oLcZoCY3dHZImhoM80qvdk6tcThQnmxgwSVqVPFxda-lCSt_dxZoLmzTJGpE_-79ZynG1DHxwPowCmtzNfbWZCjcibugwB-5aR-bZUbE0gtCl0llJ76x9LdJzrAHv6xAr7ZJ8?purpose=inline)

[mdpi.com](https://www.mdpi.com/1424-8220/20/22/6507?utm_source=chatgpt.com)

대표적인 방법은 다음과 같습니다.

- BFS (Breadth-First Search)
- DFS (Depth-First Search)
- Connected Component Labeling

예를 들어 Frontier 셀이 다음과 같다고 가정하겠습니다.

```
F F F . . . . .
F F F . . F F .
F F F . . F F .
. . . . . F F .
```

클러스터링 이후에는 다음처럼 구분됩니다.

```
A A A . . B B .
A A A . . B B .
A A A . . B B .
. . . . . B B .
```

- Cluster A: 하나의 탐색 후보
- Cluster B: 다른 탐색 후보

각 그룹은 대표 좌표를 갖습니다.

일반적으로 그룹에 포함된 셀들의 평균 좌표 또는 중앙에 가까운 안전한 셀을 대표 지점으로 선정합니다.

\\[ x_c=\frac{1}{N}\sum\_{i=1}^{N}x_i \\]

\\[ y_c=\frac{1}{N}\sum\_{i=1}^{N}y_i \\]

여기서 \\(N\\)은 클러스터에 속한 Frontier 셀의 개수입니다.

다만 단순 평균 좌표가 항상 Free 영역에 존재하는 것은 아닙니다.

따라서 실제 목표는 다음 순서로 선정하는 것이 좋습니다.

1. Frontier 클러스터 생성
2. 클러스터 중심 계산
3. 중심과 가까운 Free 셀 탐색
4. 로봇이 도달 가능한 위치인지 확인
5. Nav2에 전달할 Pose 생성

## **3.4 Frontier Goal Selection**

이제 여러 Frontier 중 어디를 먼저 탐색할지 결정해야 합니다.

여기서 중요한 것은 Frontier가 많다고 무조건 가까운 곳을 선택하면 안 된다는 것입니다.

예를 들어 다음 두 후보가 있습니다.

| 항목       | A  | B   |
| -------- | -- | --- |
| 이동 거리    | 2m | 5m  |
| 예상 탐색 공간 | 3㎡ | 15㎡ |
| 장애물 위험   | 낮음 | 중간  |
| 예상 정보량   | 낮음 | 높음  |

A는 가깝지만 새롭게 알아낼 공간이 적습니다.

B는 멀지만 더 넓은 공간을 탐색할 수 있습니다.

이러한 상황에서 정보 획득량과 이동 비용을 함께 고려해야 합니다.

기본적인 평가 함수를 다음과 같이 설계할 수 있습니다.

\\[ Score(g)= \alpha G(g) -\beta D(g) -\gamma R(g) \\]

- \\(G(g)\\): 예상 정보 획득량
- \\(D(g)\\): Nav2가 계산한 경로 비용 또는 이동 거리
- \\(R(g)\\): 위험도
- \\(\alpha,\beta,\gamma\\): 가중치

가장 높은 점수를 가진 Frontier를 다음 목표로 선택합니다.

여기서 \\(G(g)\\)는 단순히 Frontier 셀 개수로 근사할 수도 있지만, 더 발전시키려면 목표에 도착했을 때 센서가 새롭게 관측할 것으로 예상되는 영역을 계산해야 합니다.

이것은 Next-Best-View와 Information Gain 연구로 확장되는 부분입니다.

**초기 구현 권장사항:** 우선 이동 거리와 Frontier 크기만 사용하고, 이후 정보 획득량과 위험도를 추가하는 방식이 좋습니다.

# **4. Frontier 탐색 목표를 Nav2로 전달하는 과정**

여기서 구현상 중요한 부분이 있습니다.

Frontier Detector가 계산한 좌표를 Nav2에 전달할 때는 반드시 ROS 좌표계에 맞춰야 합니다.

## **4.1 Occupancy Grid의 좌표 변환**

`nav_msgs/OccupancyGrid`에는 다음 정보가 포함되어 있습니다.

- Resolution
- Width
- Height
- Origin
- Data

예를 들어 지도 해상도가 0.05m라면 셀 하나는 5cm × 5cm입니다.

지도에서 셀의 인덱스가 다음과 같다고 가정하겠습니다.

\\[ (i,j)=(100,50) \\]

지도 원점이 0,0이고 회전이 없다는 단순한 상황에서는 실제 위치가 다음과 같습니다.

\\[ x=100\times0.05=5.0m \\]

\\[ y=50\times0.05=2.5m \\]

하지만 실제 구현에서는 Origin의 위치와 방향을 함께 고려해야 합니다.

\\[ \begin{bmatrix} x\\\y \end{bmatrix} = \begin{bmatrix} x_0\\\y_0 \end{bmatrix} + R(\theta_0) \begin{bmatrix} (i+0.5)r\\\\(j+0.5)r \end{bmatrix} \\]

- \\(x_0,y_0\\): 지도 원점
- \\(\theta_0\\): 지도 원점의 방향
- \\(r\\): 지도 해상도

이 과정을 통해 Frontier 셀의 위치를 실제 월드 좌표로 변환합니다.

## **4.2 목표 Pose 생성**

Nav2는 단순한 좌표가 아니라 `geometry_msgs/PoseStamped`를 받습니다.

따라서 다음 항목이 필요합니다.

```
Header:
    frame_id: "map"

Pose:
    position:
        x: 5.0
        y: 2.5
        z: 0.0

    orientation:
        x: 0.0
        y: 0.0
        z: 0.707
        w: 0.707
```

여기서 Orientation은 로봇이 목표 지점에 도착했을 때 어느 방향을 바라볼지 지정합니다.

초기 버전에서는 Frontier 경계 방향으로 로봇이 바라보도록 설정하는 것을 추천합니다.

다만 Frontier 자체가 Unknown 셀 안에 위치하면 안 됩니다.

**목표 Pose는 반드시 실제 이동 가능한 Free 공간에 생성해야 합니다.**

## **4.3 Nav2 Action Client**

Frontier 노드는 다음 Action을 호출합니다.

```
NavigateToPose
```

ROS 2에서는 다음과 같은 방식으로 구현할 수 있습니다.

```
from nav2_msgs.action import NavigateToPosefrom rclpy.action import ActionClientself.nav_client = ActionClient(    self,    NavigateToPose,    'navigate_to_pose')
```

목표를 전달하는 흐름은 다음과 같습니다.

```
Frontier Goal
      |
      v
PoseStamped 생성
      |
      v
NavigateToPose Goal
      |
      v
Nav2 BT Navigator
      |
      v
Planner Server
      |
      v
Controller Server
      |
      v
/cmd_vel
```

Nav2의 `NavigateToPose`는 Behavior Tree Navigator가 처리하는 ROS 2 Action입니다. 경로 계획과 추종 및 복구 동작을 조합해 실행합니다.&#x20;

[image](https://www.google.com/s2/favicons?domain=https://ros-navigation.github.io\&sz=32)

Nav2 Docs+2



이것이 두 번째 이미지에서 Frontier 탐색 노드와 Nav2 사이의 연결입니다.

# **5. Cartographer와 Nav2를 함께 사용할 때의 구조**

두 번째 이미지에서 중요한 설계 결정이 하나 있습니다.

**Nav2에서 AMCL과 map_server를 제외하고 Cartographer를 Localization과 Mapping의 기준 시스템으로 사용하겠다는 것입니다.**

이것은 SLAM을 수행하는 동안에는 타당한 구조입니다.

다만 왜 가능한지 정확히 이해해야 합니다.

## **5.1 AMCL은 왜 제외하는가?**

일반적인 Nav2 시스템에서는 다음과 같이 구성합니다.

```
Saved Map
   |
   v
map_server
   |
   v
AMCL
   |
   v
map -> odom
   |
   v
Nav2
```

AMCL은 이미 만들어진 지도에서 로봇의 위치를 추정합니다.

즉, 새로운 지도를 작성하는 역할은 하지 않습니다.

반면 Cartographer는 SLAM을 수행하면서 다음 정보를 제공합니다.

```
LiDAR + Odometry
       |
       v
  Cartographer
       |
       +------> /map
       |
       +------> map -> odom
```

따라서 Mapping 중에는 Cartographer가 위치 보정과 지도 생성을 담당합니다.

이때 AMCL까지 동시에 `map → odom`을 발행하도록 구성하면 TF 충돌이 발생할 수 있습니다.

그래서 이번 구조에서는 AMCL을 제외하는 것이 맞습니다.

다만 다음 두 가지는 구분해야 합니다.

| 구성                       | Mapping 중 |
| ------------------------ | --------- |
| Cartographer             | 실행        |
| Occupancy Grid Publisher | 실행        |
| AMCL                     | 제외        |
| map_server               | 제외        |
| Nav2 Planner             | 실행        |
| Nav2 Controller          | 실행        |
| Nav2 Costmap             | 실행        |

`map_server`를 제외한다고 해서 Nav2가 지도를 사용하지 않는 것은 아닙니다.

Cartographer가 발행하는 `/map`을 Nav2의 Global Costmap Static Layer가 구독하도록 설정하면 됩니다.

또한 Cartographer의 Occupancy Grid Publisher가 실제로 `/map`을 제공하는지 확인해야 합니다.

## **5.2 Nav2 Costmap 구성**

Nav2에는 두 종류의 Costmap이 중요합니다.

[ROS Navigation Basics  | RoboticsTomorrow](https://images.openai.com/static-rsc-4/kj7ToUTjNi58wMuLqA6AN_vqc8KKGTHbHRrLLGC4VTB-qa3ss43hQUhpKWgRB2jfGcQs_4sOl6EUf16V01m9aObXFG8PGXlQ5HU8LDxR7NxDXD6q3NTVPV_PAQIipKW34FjIzsUHPxPVs4eI_DgNJTmP5_Rok8Mcb9xIvi3Qyzw?purpose=inline)

**Global Costmap**

전체 지도에서 목적지까지의 경로를 계산하는 데 사용합니다.

[Velocity Estimation and Cost Map Generation for Dynamic Obstacle Avoidance of ROS Based AMR](https://images.openai.com/static-rsc-4/JA7Os_y-KsjJ7pKGdFPgstm1biTtMIBzCzsry9qoKM8JbzQuguT47c9ERdXn9rPgVjCQAxJVmVqsRs9OtadQrahFLhqCzlDDRobQ2Xf0QzO5FvLcPZb8ZCUnVCA7THIN-phALUQYQeE9y1jD6j4FSTL7rCWD5IuSrOKHvjQ2pQ8?purpose=inline)

**Local Costmap**

로봇 주변 장애물과 실시간 주행 상황을 반영합니다.

추천 구조는 다음과 같습니다.

| 설정                 | Global Costmap | Local Costmap |
| ------------------ | -------------- | ------------- |
| Global Frame       | `map`          | `odom`        |
| Robot Base         | `base_link`    | `base_link`   |
| Static Layer       | 사용             | 선택            |
| Obstacle Layer     | 사용             | 사용            |
| Inflation Layer    | 사용             | 사용            |
| Observation Source | LiDAR          | LiDAR         |
| Update             | 지도 기반          | 실시간           |

실제 설정에서는 로봇의 크기, 안전거리, LiDAR 위치, 센서 범위를 반영해야 합니다.

특히 Frontier 목표가 벽에 너무 가까운 위치로 선택되더라도 Nav2 Costmap이 해당 목표를 거부하거나 경로 계획에 실패할 수 있습니다.

따라서 Frontier Detector에서 먼저 목표를 필터링하고, Nav2의 경로 계획으로 최종 검증하는 이중 구조가 좋습니다.

# **6. Auto SLAM을 실제로 적용하는 전체 실행 과정**

이제 앞에서 설명한 이론을 하나의 실행 시스템으로 연결하겠습니다.

여기서 Auto SLAM Manager가 핵심입니다.

일반 SLAM은 사용자가 실행 명령을 입력합니다.

```
ros2 launch cartographer_ros ...
```

하지만 Auto SLAM에서는 Manager가 현재 상태를 확인하고 실행을 관리합니다.

## **6.1 전체 실행 순서**

## **Auto SLAM 실행 파이프라인**

1. **System Initialization**

   Isaac Sim, ROS 2, 로봇, 센서 초기화
2. **Sensor Validation**

   `/scan`, `/odom`, `/tf` 데이터 검사
3. **SLAM Initialization**

   Cartographer 실행 및 TF 연결 확인
4. **Map Initialization**

   초기 지도 생성 및 로봇 위치 확인
5. **Frontier Detection**

   Unknown과 Free 영역의 경계 검출
6. **Frontier Selection**

   거리, 정보량, 위험도 기반 목표 선택
7. **Autonomous Navigation**

   Nav2로 목표 전달 및 주행
8. **Map Update**

   새로운 센서 데이터로 지도 갱신
9. **Exploration Decision**

   추가 Frontier가 있는지 확인하고 반복
10. **Completion & Save**

    탐색 종료 판정 및 지도 저장

## **6.2 자동 초기화 및 센서 검사**

Auto SLAM Manager가 시작되면 가장 먼저 센서를 검사합니다.

예를 들어 다음 조건을 만족해야 합니다.

| 검사 항목     | 성공 조건 예시                  |
| --------- | ------------------------- |
| LiDAR     | 최근 메시지 수신                 |
| Odometry  | 최근 메시지 수신                 |
| TF        | `odom → base_link` 조회 성공  |
| LiDAR TF  | `base_link → laser` 조회 성공 |
| Frame ID  | 설정과 일치                    |
| Timestamp | 유효하고 정상적으로 증가             |
| 데이터       | 유효한 거리값 존재                |

단순히 토픽이 존재하는지만 검사해서는 안 됩니다.

실제 센서 메시지가 계속 들어오고 있는지 확인해야 합니다.

예를 들어 `/scan` 토픽은 존재하지만 5초 동안 데이터가 들어오지 않는다면 센서는 정상이라고 볼 수 없습니다.

검사 결과는 다음과 같이 정의할 수 있습니다.

```
SENSOR_CHECK

LIDAR       : READY
ODOMETRY    : READY
TF          : READY
TIMESTAMP   : READY

RESULT      : SYSTEM_READY
```

실패한다면 SLAM을 실행하지 않고 오류 상태로 전환합니다.

## **6.3 Cartographer 실행**

센서가 준비되면 Cartographer를 실행합니다.

이때 중요한 것은 실행 여부가 아니라 정상적인 SLAM 상태인지 확인하는 것입니다.

확인할 사항은 다음과 같습니다.

```
/scan
    |
    v
Cartographer
    |
    +----> /map
    |
    +----> /tf
    |
    +----> /submap_list
```

실제 토픽 이름과 발행 주기는 사용하는 Cartographer 설정 및 Launch 파일에 따라 확인해야 합니다.

다음 명령으로 확인할 수 있습니다.

```
ros2 topic list
```

```
ros2 topic info /scan
ros2 topic info /map
```

```
ros2 run tf2_ros tf2_echo map odom
```

```
ros2 run tf2_ros tf2_echo odom base_link
```

특히 `map → odom`이 정상적으로 연결되지 않는다면 Frontier 탐색을 시작하면 안 됩니다.

## **6.4 Frontier 탐색 루프**

이제 핵심 알고리즘이 실행됩니다.

```
while exploration_active:    grid = get_current_map()    frontiers = detect_frontiers(grid)    clusters = cluster_frontiers(frontiers)    candidates = evaluate_candidates(clusters)    goal = select_best_goal(candidates)    if goal is None:        finish_exploration()        break    result = navigate_to_goal(goal)    if result == "SUCCEEDED":        update_map()    elif result == "FAILED":        blacklist_goal(goal)    elif result == "CANCELED":        handle_cancellation()
```

위 코드는 전체 동작을 표현한 의사 코드입니다.

실제 ROS 2에서는 Nav2 Action을 비동기 방식으로 실행하고, 지도 갱신과 탐색 상태 감시를 별도 콜백이나 타이머로 처리해야 합니다.

특히 `get_current_map()`에서 매번 지도 전체를 무조건 다시 계산하기보다는 지도 업데이트 시점과 변경 영역을 고려해 Frontier를 갱신하는 방식이 효율적입니다.

## **6.5 실패한 Frontier 처리**

여기서 반드시 구현해야 하는 것이 Frontier Blacklist입니다.

예를 들어 Frontier A를 선택했습니다.

그런데 Nav2가 해당 목표로 이동하지 못했습니다.

이유는 여러 가지일 수 있습니다.

- 벽이나 장애물로 막혀 있음
- 목표 지점이 Costmap에서 장애물로 판단됨
- 좁은 통로로 진입 불가능
- 경로 계획 실패
- 로봇이 움직이지 못함

이때 동일한 Frontier A를 계속 선택하면 무한 반복이 발생합니다.

따라서 실패한 목표를 일정 시간 제외해야 합니다.

```
Frontier A
    |
    v
Nav2 Navigation
    |
    v
FAILED
    |
    v
Blacklist A
    |
    v
Select Frontier B
```

다만 Blacklist를 영구적으로 적용하면 안 됩니다.

이후 지도에 변화가 생겨 해당 경로가 열릴 수 있기 때문입니다.

따라서 다음 조건 중 하나를 만족하면 재검토할 수 있도록 해야 합니다.

- 일정 시간 경과
- 해당 영역의 Costmap 변화
- 지도 갱신
- 새로운 경로 생성 가능

## **6.6 탐색 종료 판정**

Frontier가 더 이상 발견되지 않는다고 무조건 탐색을 종료하면 안 됩니다.

예를 들어 로봇 앞에 장애물이 있어서 모든 Frontier에 도달하지 못할 수도 있습니다.

이 경우에는 탐색 완료가 아니라 탐색 실패 또는 부분 완료입니다.

따라서 종료 조건을 구분해야 합니다.

| 상태       | 의미                           |
| -------- | ---------------------------- |
| COMPLETE | 도달 가능한 Frontier가 더 이상 없음     |
| PARTIAL  | 일부 공간을 탐색했지만 도달 불가능 영역이 남음   |
| FAILED   | SLAM 또는 Navigation 문제로 탐색 불가 |
| TIMEOUT  | 정해진 탐색 시간이 초과됨               |
| STOPPED  | 사용자가 중단함                     |

또한 종료 판정에는 다음을 활용할 수 있습니다.

- 일정 시간 동안 새로운 지도 영역이 발견되지 않음
- 모든 탐색 가능한 Frontier가 소진됨
- 남은 Frontier가 최소 크기보다 작음
- 남은 Frontier가 모두 반복적으로 실패함

이렇게 하면 실제로 사용할 수 있는 탐색 완료 판정이 됩니다.

# **7. Auto SLAM과 VLA 미션 시스템의 통합**

첫 번째 이미지에서 가장 중요한 부분입니다.

현재 전체 작업 흐름은 다음과 같습니다.

```
회차 배치 및 환경 구성
       |
       v
주문 접수
       |
       v
Nav2 주행
       |
       v
태그 / ROI / VLM 인식
       |
       v
VLA 정책
       |
       v
decide()
       |
       v
reobserve
       |
       v
IK / cuMotion
       |
       v
파지 판정
       |
       v
반복 실험
```

여기에 Frontier Exploration을 연결하려면 Mission Manager가 필요합니다.

왜냐하면 로봇이 미탐색 영역을 탐색하는 중에 물체가 발견되면 탐색을 계속할지, 물체 작업을 수행할지 판단해야 하기 때문입니다.

## **7.1 Mission Manager가 필요한 이유**

SLAM은 지도를 만드는 역할입니다.

Frontier는 탐색할 위치를 찾는 역할입니다.

VLA는 작업 행동을 선택하는 역할입니다.

이 세 가지를 조정하는 상위 시스템이 필요합니다.

추천하는 Mission Manager의 상태는 다음과 같습니다.

| 상태                   | 역할            |
| -------------------- | ------------- |
| IDLE                 | 대기            |
| EXPLORING            | Frontier 탐색   |
| OBJECT_DETECTED      | 작업 대상 발견      |
| NAVIGATING_TO_OBJECT | 작업 대상 접근      |
| PERCEIVING           | 물체 및 작업 공간 인식 |
| VLA_INFERENCE        | 행동 결정         |
| REOBSERVING          | 결과 재확인        |
| MANIPULATING         | 파지 실행         |
| VERIFYING            | 파지 성공 여부 판정   |
| RESUMING_EXPLORATION | 탐색 재개         |
| COMPLETED            | 미션 완료         |

## **7.2 전체 통합 구조**

## **Frontier + VLA 통합 구조**

**Mission Manager**

현재 수행할 작업 결정

**Exploration Branch**

Frontier Detector

Goal Selector

Nav2

**Manipulation Branch**

Perception

VLA / Decide

IK / cuMotion

**Mission Result / Map Update**

작업 결과를 기록하고 다음 상태로 전환

여기서 추천하는 실행 방식은 다음과 같습니다.

1. 로봇이 Frontier를 탐색합니다.
2. 카메라를 이용해 작업 대상 후보를 발견합니다.
3. Mission Manager가 탐색을 일시 정지합니다.
4. Nav2가 작업 대상 근처로 이동합니다.
5. Perception이 ROI와 물체 위치를 분석합니다.
6. VLA가 7개 Action 중 하나를 선택합니다.
7. `decide()`가 실행 가능 여부를 판단합니다.
8. 필요한 경우 Re-observe Loop를 실행합니다.
9. IK와 cuMotion으로 파지를 실행합니다.
10. 파지 결과를 검증합니다.
11. 미션이 끝나면 Frontier 탐색을 재개합니다.

주의할 점은 VLA가 물체를 발견했다고 무조건 파지하는 것은 아니라는 것입니다.

작업 가능 거리, 로봇팔의 도달 가능 범위, 충돌 가능성 등을 검증해야 합니다.

# **8. 실제 구현할 ROS 2 패키지 구조**

이제 이 아키텍처를 실제 코드로 옮길 수 있도록 패키지를 설계하겠습니다.

기존에 작성하신 코드와 파일을 최대한 재사용하는 방향입니다.

현재 확인된 파일 상태는 다음과 같습니다.

| 기존 파일                | 현재 상태            | 활용 방향           |
| -------------------- | ---------------- | --------------- |
| `sim/scene.py`       | 존재               | Isaac Sim 환경 구성 |
| `sim/ros_io.py`      | 존재               | ROS 2 통신        |
| `chat.py`            | 존재               | 주문 입력           |
| `nav2.yaml`          | 존재               | Nav2 설정         |
| Cartographer 설정      | 존재               | SLAM 설정         |
| `perception.py`      | 없음               | 신규 개발           |
| `prepare_yolo.py`    | 일부 도구 존재         | 인식 모델 준비        |
| `learning/policy.py` | 존재               | VLA 정책          |
| `actions.py`         | 존재               | Action 정의       |
| `exercise.py`        | 없음               | 실행 및 평가 로직      |
| `cuMotion`           | 존재               | 모션 계획           |
| `mission.py`         | IK bench_pick 없음 | 미션 통합 및 파지 실행   |

여기에 다음 패키지를 추가하는 것을 권장합니다.

## **8.1 최종 디렉터리 구조**

```
robot_ws/
└── src/
    │
    ├── robot_interfaces/
    │   ├── msg/
    │   │   ├── SensorStatus.msg
    │   │   ├── FrontierInfo.msg
    │   │   └── MissionStatus.msg
    │   │
    │   └── srv/
    │       ├── StartExploration.srv
    │       └── SaveMap.srv
    │
    ├── auto_slam/
    │   ├── auto_slam/
    │   │   ├── auto_slam_manager.py
    │   │   ├── sensor_monitor.py
    │   │   ├── slam_monitor.py
    │   │   ├── map_monitor.py
    │   │   └── recovery_manager.py
    │   └── config/
    │       └── auto_slam.yaml
    │
    ├── frontier_exploration/
    │   ├── frontier_exploration/
    │   │   ├── frontier_detector.py
    │   │   ├── frontier_cluster.py
    │   │   ├── frontier_selector.py
    │   │   ├── goal_validator.py
    │   │   └── blacklist_manager.py
    │   └── config/
    │       └── frontier.yaml
    │
    ├── mission_manager/
    │   ├── mission_manager/
    │   │   ├── mission_manager.py
    │   │   ├── mission_state.py
    │   │   └── task_scheduler.py
    │   └── config/
    │       └── mission.yaml
    │
    ├── perception/
    │   └── perception.py
    │
    ├── learning/
    │   └── policy.py
    │
    ├── manipulation/
    │   ├── actions.py
    │   ├── decide.py
    │   ├── reobserve.py
    │   ├── grasp_executor.py
    │   └── grasp_evaluator.py
    │
    └── bringup/
        └── launch/
            ├── simulation.launch.py
            ├── slam.launch.py
            ├── navigation.launch.py
            ├── exploration.launch.py
            └── full_system.launch.py
```

이 구조에서 핵심은 `auto_slam`, `frontier_exploration`, `mission_manager`를 분리한 것입니다.

각각의 역할이 다르기 때문입니다.

### **auto_slam**

SLAM 시스템의 실행과 상태를 관리합니다.

### **frontier_exploration**

지도에서 탐색할 위치를 찾고 Nav2에 전달합니다.

### **mission_manager**

탐색과 VLA 작업 사이의 우선순위를 관리합니다.

이렇게 분리하면 나중에 Cartographer를 SLAM Toolbox로 바꾸거나, Frontier 알고리즘을 다른 방법으로 교체해도 전체 시스템을 수정할 필요가 없습니다.

## **8.2 ROS 2 인터페이스 설계**

다음은 핵심 통신 인터페이스입니다.

| Publisher       | Topic / Action                  | Subscriber            |
| --------------- | ------------------------------- | --------------------- |
| Isaac Sim       | `/scan`                         | Cartographer          |
| Isaac Sim       | `/odom`                         | Cartographer / TF     |
| Isaac Sim       | `/tf`                           | 전체 시스템                |
| Cartographer    | `/map`                          | Frontier / Nav2       |
| Frontier        | `/exploration/frontier_markers` | RViz2                 |
| Frontier        | `/navigate_to_pose`             | Nav2                  |
| Nav2            | `/cmd_vel`                      | diff_drive_controller |
| Perception      | `/perception/object_candidates` | Mission Manager       |
| VLA             | `/vla/action`                   | Decide                |
| Mission Manager | `/mission/state`                | 각 작업 노드               |

여기서 추천하는 추가 인터페이스는 다음과 같습니다.

```
/auto_slam/status
/auto_slam/health
/exploration/status
/exploration/current_goal
/exploration/frontier_count
/mission/state
/mission/result
/manipulation/result
```

이렇게 구성하면 전체 시스템의 상태를 RViz2나 별도 대시보드에서 확인할 수 있습니다.

# **9. Auto SLAM에서 반드시 구현해야 하는 자동화 기능**

이번 프로젝트에서 Auto SLAM이라고 부르려면 최소한 다음 기능을 구현하는 것이 좋습니다.

단순히 Cartographer를 실행하고 Frontier를 찾아 이동하는 것만으로는 자동 탐색 시스템은 되지만, Auto SLAM의 자동 관리 기능은 제한적입니다.

| 기능                       | 설명              | 구현 우선순위 |
| ------------------------ | --------------- | ------- |
| Sensor Auto Check        | 센서 자동 검사        | P0      |
| SLAM Auto Launch         | SLAM 자동 실행      | P0      |
| TF Validation            | 좌표계 검증          | P0      |
| Map Monitoring           | 지도 갱신 감시        | P0      |
| Frontier Detection       | 미탐색 경계 검출       | P0      |
| Goal Selection           | 탐색 목표 자동 선택     | P0      |
| Navigation Feedback      | 주행 성공·실패 판단     | P0      |
| Failure Recovery         | 실패 목표 제외 및 복구   | P1      |
| Auto Save                | 지도 자동 저장        | P1      |
| Map Quality Evaluation   | 지도 품질 평가        | P1      |
| Parameter Adaptation     | 파라미터 자동 조정      | P2      |
| SLAM Algorithm Selection | SLAM 알고리즘 자동 선택 | P2      |

여기서 P0은 최초 동작을 위해 반드시 필요한 기능입니다.

처음부터 알고리즘 자동 선택까지 구현할 필요는 없습니다.

현재는 Cartographer 하나로 고정하고, 센서 검사와 자동 실행 및 탐색에 집중하는 것이 좋습니다.

## **9.1 자동 파라미터 최적화는 언제 적용해야 하는가?**

이 부분은 순서를 잘 지켜야 합니다.

초기부터 Bayesian Optimization이나 Reinforcement Learning을 적용하면 실험 결과가 왜 달라지는지 해석하기 어려워집니다.

추천하는 순서는 다음과 같습니다.

**Level 1. Manual Configuration**

기본 Cartographer 설정을 고정하고 안정적인 지도를 생성합니다.

**Level 2. Rule-based Configuration**

센서 주기와 데이터 품질을 기준으로 미리 정한 설정을 선택합니다.

**Level 3. Parameter Search**

여러 설정을 실험하고 지도 품질을 비교합니다.

**Level 4. Adaptive Optimization**

환경과 실험 결과를 기반으로 적합한 설정을 자동 선택합니다.

특히 Cartographer의 Submap 크기, Scan Matching 관련 설정, Loop Closure 관련 설정 등을 조정할 때는 지도 품질과 처리 시간의 변화를 함께 측정해야 합니다.

# **10. 실제 논문에 근거한 설계 검증**

여기서는 이번 시스템을 뒷받침하는 연구들을 정리하겠습니다.

Auto SLAM은 특정 하나의 알고리즘을 의미하지 않기 때문에, 여러 연구 분야의 원리를 결합해야 합니다.

## **10.1 Frontier-Based Exploration**

[PPT - Localization and Map Making: Part II PowerPoint Presentation, free download - ID:1733106](https://images.openai.com/static-rsc-4/gG3JcNOSQfBXAHBr1eUgw-GSM9VQyxb4OwrKu1bvoCokqT3XxU6eUgyeOp2W6XbyLSi2Z8j2ldsWtx3WbQm0oRy7nDN61Zg641giWr0CIGEPgeDg9EdMFuZYsOnrh3areqdVRWhrOBmVAYns-Y_oO0unkC0UoWOPZnDLpJitBh0?purpose=inline)

**Yamauchi, 1997**

*A Frontier-Based Approach for Autonomous Exploration*

[논문 원문 PDF](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf?utm_source=chatgpt.com#page=1)

IEEE CIRA 1997, pp. 146–151

이번 프로젝트에서 가장 직접적으로 참고해야 하는 논문입니다.

핵심 내용:

- Occupancy Grid 기반 Frontier 검출
- 열린 공간과 미탐색 공간의 경계 정의
- Frontier로 이동하는 탐색 전략
- 실제 로봇을 이용한 실내 탐색 실험

이번 프로젝트의 `frontier_detector.py`와 `frontier_selector.py`를 설계할 때 가장 먼저 읽어야 할 자료입니다.

## **10.2 Exploration과 Localization의 통합**

[(PDF) Uncertainty-Aware Autonomous Robot Exploration Using Confidence-Rich Localization and Mapping](https://images.openai.com/static-rsc-4/R6vEcGMubtsPNfXdK3nBtogzFYSoflTucgxtwIvsx4ylVMkzPdkG4nzLUgH6lmHTwVujKy88aLYvTnSdZ4YfBsgNBiBB7DdQlgVzujzO5ZbiEcrEPuJ45xa4YDWeXoqVBBXT6N1fQ2HjAS_NEIccWxmxW7IoOac0V0-N9Nfu2cI?purpose=inline)

**Yamauchi, Schultz & Adams, 1999**

*Integrating Exploration and Localization for Mobile Robots*

[논문 및 초록](https://journals.sagepub.com/doi/10.1177/105971239900700204?utm_source=chatgpt.com)

이 연구는 탐색과 위치 추정을 함께 고려합니다.

중요한 문제는 다음과 같습니다.

- 지도를 만들려면 위치를 알아야 합니다.
- 위치를 정확히 알아내려면 지도도 필요합니다.

이 상호 의존성을 해결하기 위해 Frontier Exploration과 지속적인 Localization을 결합합니다.

이번 프로젝트에서 Cartographer와 Frontier를 연동하는 이론적 배경으로 적절합니다.

## **10.3 Cartographer와 Loop Closure**

[Real-Time Loop Closure in 2D LIDAR SLAM | PDF | Lidar | Applied Mathematics](https://images.openai.com/static-rsc-4/cifb1dI_-GkvruOA0DtN8FrcvnQcHK5PzUiI2gZafIyAt0U7yMIQvtPmcFr-UAZjUYiwL9YRE9cUm7HO71BLvcyGEhekqRrDuY8PNMXVE4KdH2y8isnare0hC3IZJDidOKhOQNCLXXyvncovFb9SG-iEswbIXxXoJCAqQqXLu-M?purpose=inline)

**Hess et al., 2016**

*Real-Time Loop Closure in 2D LIDAR SLAM*

[Google Research 논문 소개](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/?utm_source=chatgpt.com)

IEEE ICRA 2016, pp. 1271–1278

Cartographer의 핵심 연구입니다.

논문에서 다루는 내용:

- Submap 생성
- Scan-to-Submap Matching
- Branch-and-Bound 탐색
- Pose Graph Optimization
- Loop Closure

특히 Scan-to-Submap Matching과 Loop Closure를 이해해야 Cartographer가 지도를 어떻게 보정하는지 이해할 수 있습니다.

이 논문은 이번 프로젝트의 `cartographer` 설정을 분석할 때 중요합니다.

## **10.4 Nav2의 Behavior Tree**

Nav2는 단순한 경로 계산 패키지가 아닙니다.

Behavior Tree를 통해 경로 계획, 경로 추종, 재계획 및 복구를 관리합니다.

다음 공식 자료를 참고하면 됩니다.

- [Nav2 Behavior Tree Navigator](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/?utm_source=chatgpt.com)
- [Nav2 Detailed Behavior Tree Walkthrough](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/?utm_source=chatgpt.com)
- [NavigateToPose Action](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/NavigateToPose/?utm_source=chatgpt.com)

이번 프로젝트에서는 Frontier 노드가 Nav2 내부 알고리즘을 직접 구현할 필요가 없습니다.

Nav2의 Action을 호출하면 됩니다.

즉, 탐색 목표 결정과 실제 경로 실행을 분리할 수 있습니다.

# **11. 실험 설계: 무엇을 측정해야 Auto SLAM이 완성되는가?**

이번 프로젝트에서 마지막으로 중요한 부분입니다.

실험 없이 지도만 생성하면 SLAM이 작동한다는 사실만 확인할 수 있습니다.

하지만 Auto SLAM 시스템이 얼마나 효율적인지, 안정적인지, 자동화가 제대로 이루어졌는지는 확인할 수 없습니다.

따라서 처음부터 실험 계획을 설계하는 것이 좋습니다.

## **11.1 실험 환경**

Isaac Sim에서 다음과 같은 환경을 구성하는 것을 추천합니다.

[Autonomous Mapping with SMACC & Isaac Sim (with VIDEO!) - ROS General - Open Robotics Discourse](https://images.openai.com/static-rsc-4/q8gjUGCvANWpcD0l4JqPsVtIe0EDfVBX17VwwtS2db_pZMg4xBT85xmGoaoypCUA81KUc5iFs4OEZtCDwXUSFbjGomzA5harmHaQYsz2R2yyLxo86bE3Bo9ET3B6kIVNhw0q5-_GG0Mlr76sx2Vui0pMlne6Qc1i1BsS7gB8j_g?purpose=inline)

[Tutorial for Visual SLAM with Isaac Sim — isaac_ros_docs  documentation](https://images.openai.com/static-rsc-4/VcluMTzd_xxXekAe-iMJR1U_vT9FxAaVZfp6Pf0UKEBZbaSLywm88jahkkjF0NBq46KmrS4tLdPb_ig3nQnvNJES2RKeFFFMUFRJWYWmNFiMgJx8YAU9o0_Pg5daB1qyUdtZkrwy508Re95V542oCWNQt4eCaVktrKaTkbAfVnQ?purpose=inline)

[GitHub - Caian/zero-to-slam: Containerized ROS2 SLAM and navigation inside Omniverse Isaac Sim](https://images.openai.com/static-rsc-4/igDiDlcCALrHEdtyW50IEGZgKL7H7n6y5KDUxyM4swJpggLtMxgw5Ee8p0EjaWFG2DJiH1j-REvCKVoLDq9Z_PS6nDLeNiWqbZJQ8qFSc26z1V7nHeGn36lZnZ47yAwY-VeXXh2UCR4H_IUmsapaqBe5XHbutXLkLd8BPU-jz3g?purpose=inline)

12

| 환경           | 목적                    |
| ------------ | --------------------- |
| 직선 복도        | 기본 SLAM 및 Odometry 검증 |
| ㄱ자 복도        | 회전과 Scan Matching 검증  |
| 사각형 공간       | Loop Closure 검증       |
| 여러 방이 연결된 환경 | Frontier 탐색 검증        |
| 장애물이 많은 환경   | Nav2 경로 계획 검증         |
| 막힌 통로가 있는 환경 | 실패 처리 및 복구 검증         |

처음부터 복잡한 창고를 만들기보다는 직선 복도부터 시작하는 것이 좋습니다.

## **11.2 측정 지표**

다음 지표를 실험 결과로 저장하는 것을 권장합니다.

| 지표                    | 측정 목적               |
| --------------------- | ------------------- |
| ATE                   | 실제 궤적과 추정 궤적의 전체 오차 |
| RPE                   | 구간별 상대 이동 오차        |
| Map Coverage          | 탐색 영역 비율            |
| Exploration Time      | 전체 탐색 소요 시간         |
| Path Length           | 로봇 총 이동 거리          |
| Frontier Success Rate | Frontier 목표 도달 성공률  |
| Navigation Failure    | 주행 실패 횟수            |
| SLAM Processing Time  | SLAM 연산 시간          |
| Recovery Success Rate | 오류 복구 성공률           |

ATE와 RPE를 계산하려면 Isaac Sim에서 Ground Truth 궤적을 확보해야 합니다.

이것은 시뮬레이션을 활용하는 큰 장점입니다.

실제 로봇에서는 정확한 Ground Truth를 확보하기 어렵지만 Isaac Sim에서는 로봇의 실제 자세를 기록해 SLAM 추정 결과와 비교할 수 있습니다.

## **11.3 반복 실험 계획**

최소한 다음과 같은 비교 실험을 권장합니다.

| 실험     | 조건                   | 확인할 내용      |
| ------ | -------------------- | ----------- |
| EXP-01 | SLAM만 실행             | 기본 지도 품질    |
| EXP-02 | SLAM + Frontier      | 자동 탐색 가능 여부 |
| EXP-03 | Frontier + Nav2      | 목표 도달 성공률   |
| EXP-04 | Frontier + Blacklist | 실패 목표 반복 방지 |
| EXP-05 | Auto SLAM 전체         | 자동 초기화 및 종료 |
| EXP-06 | Auto SLAM + VLA      | 탐색과 파지 통합   |

각 실험은 동일한 환경과 시작 위치에서 여러 번 반복하는 것이 좋습니다.

그리고 결과는 rosbag으로 기록합니다.

```
experiments/
├── exp_001/
│   ├── metadata.yaml
│   ├── rosbag/
│   ├── map.pgm
│   ├── map.yaml
│   └── metrics.json
│
├── exp_002/
│   ├── metadata.yaml
│   ├── rosbag/
│   ├── map.pgm
│   ├── map.yaml
│   └── metrics.json
│
└── reports/
    ├── trajectory_error.csv
    ├── exploration_time.csv
    └── success_rate.csv
```

이렇게 해야 단순히 작동하는 로봇을 넘어 실험 결과로 성능을 증명할 수 있습니다.

# **12. 최종 개발 단계와 작업 순서**

이제 실제 개발 순서를 확정하겠습니다.

제가 추천하는 방식은 전체 시스템을 한꺼번에 만들지 않고, 각 계층을 검증한 다음 연결하는 것입니다.

## **개발 마일스톤**

**M1. Simulation Interface**

기반 작업

- Isaac Sim 환경 및 로봇 검증
- `/scan`, `/odom`, `/tf` 검증
- `cmd_vel` 구동 검증
- 좌표계 검증

완료 기준: ROS 2에서 로봇을 움직이고 센서 데이터를 받을 수 있음

**M2. Cartographer SLAM**

- Cartographer 실행
- Occupancy Grid 발행
- `map → odom` 확인
- RViz2 지도 확인
- Loop Closure 실험

완료 기준: 로봇 이동에 따라 지도가 생성되고 위치가 보정됨

**M3. Nav2 Integration**

- AMCL 제외
- map_server 제외
- Global / Local Costmap 설정
- Planner / Controller 설정
- NavigateToPose 테스트

완료 기준: 직접 입력한 목표 좌표까지 자율주행 가능

**M4. Frontier Exploration**

- Frontier Detection
- Clustering
- Goal Selection
- Nav2 Action 연결
- Blacklist
- 탐색 종료 판정

완료 기준: 로봇이 스스로 미탐색 영역을 찾아 이동

**M5. Auto SLAM Manager**

- Sensor Auto Check
- SLAM Auto Launch
- 상태 모니터링
- 오류 복구
- 지도 저장
- 자동 평가

완료 기준: 시스템 실행부터 지도 저장까지 자동 수행

**M6. VLA Mission Integration**

- Mission Manager
- 물체 발견 시 탐색 중단
- Perception
- VLA Action
- Re-observe
- IK / cuMotion
- 파지 결과 검증

완료 기준: 탐색과 물체 작업을 하나의 미션으로 수행

**M7. Experiment & Evaluation**

- 반복 실험
- rosbag 수집
- ATE / RPE
- 탐색 성공률
- 지도 품질
- 결과 분석 및 보고서

완료 기준: 시스템의 성능을 수치로 증명

## **13. 지금 아키텍처에서 수정해야 할 사항**

두 이미지의 내용을 기준으로 실제 구현에 들어가기 전에 다음 사항을 확정하는 것이 좋겠습니다.

| 항목                | 현재 설계        | 권장 수정                       |
| ----------------- | ------------ | --------------------------- |
| SLAM              | Cartographer | 유지                          |
| AMCL              | 제외           | Mapping 중 제외                |
| map_server        | 제외           | Mapping 중 제외                |
| `/map`            | Cartographer | Occupancy Grid Publisher 확인 |
| Frontier          | 신규           | 독립 ROS 2 노드                 |
| Nav2              | 설정 존재        | Costmap 및 Controller 검증     |
| Mission Manager   | 없음           | 신규 개발                       |
| Auto SLAM Manager | 없음           | 신규 개발                       |
| Re-observe        | 없음           | Perception으로 돌아가는 별도 루프     |
| 파지 판정             | 일부 참고 코드     | 실제 성공 판정 구현                 |
| 지도 저장             | 없음           | 자동 저장 및 완료 판정 구현            |

특히 세 가지를 반드시 주의해야 합니다.

**① TF 중복 발행 금지**

`odom → base_link`는 하나의 시스템만 발행해야 합니다.

예를 들어 Isaac Sim의 `ros_io.py`가 발행하고 `diff_drive_controller`도 발행하면 충돌할 수 있습니다.

다음처럼 책임을 명확하게 정하십시오.

```
Isaac Sim / ros_io
    |
    +---- /scan
    |
    +---- /odom
    |
    +---- odom -> base_link
                (단일 발행자)

Cartographer
    |
    +---- map -> odom
```

실제 `ros_io.py`와 `diff_drive_controller` 중 어느 쪽이 Odometry와 TF를 담당할지는 현재 시뮬레이션 구현을 확인하고 결정해야 합니다.

**② Frontier 목표는 Nav2로 검증**

Frontier가 발견되었다고 반드시 도달할 수 있는 것은 아닙니다.

따라서 Frontier 노드에서 후보를 생성하고, Nav2의 경로 계획 가능 여부를 확인한 다음 최종 목표로 선정하는 구조가 좋습니다.

**③ 탐색 종료와 작업 완료를 구분**

Frontier가 소진되었다는 것은 탐색 가능한 공간이 더 이상 발견되지 않았다는 의미입니다.

주문한 물체를 모두 파지했다는 의미는 아닙니다.

따라서 Mission Manager가 탐색 완료와 작업 완료를 별도로 관리해야 합니다.

# **14. 최종적으로 완성할 시스템**

제가 생각하는 이번 프로젝트의 최종 동작 시나리오는 다음과 같습니다.

[光米科技 - 空间智能落地专家](https://images.openai.com/static-rsc-4/OVaBdOsZ6PQRghUPJG5feNFw4ZxYFzocjdk8Tt2deBDUAcloLDlUuTrkUhJva6tXAHdnJRi95Yl6FIQ1cBo10XLNb7V8-HgfCbMWaXWb1jftWrOvTXVVQfLBQPSpAxleHNkqKt0VuWLLROjJ00bd2aalzawhV1HsO8iJ8SMVzas?purpose=inline)

[gimi-ai.com](https://gimi-ai.com/?utm_source=chatgpt.com)

1. Isaac Sim에서 환경과 로봇을 불러옵니다.
2. Auto SLAM Manager가 센서 상태를 검사합니다.
3. Cartographer가 SLAM을 시작합니다.
4. Frontier Explorer가 탐색 목표를 찾습니다.
5. Nav2가 해당 위치까지 로봇을 이동시킵니다.
6. 로봇이 이동하면서 지도를 갱신합니다.
7. 카메라에서 작업 대상이 발견되면 Mission Manager가 탐색을 일시 중단합니다.
8. Perception과 VLA가 작업 대상을 분석합니다.
9. `decide()`가 행동을 선택합니다.
10. 필요하면 Re-observe Loop를 실행합니다.
11. IK와 cuMotion으로 파지를 수행합니다.
12. 파지 성공 여부를 검증합니다.
13. 미션이 끝나면 Frontier 탐색을 재개합니다.
14. 탐색 가능한 영역이 소진되면 지도를 저장합니다.
15. 전체 실험 결과를 기록합니다.

여기서 추가로 고려할 사항은 **VLA 작업을 수행하는 동안 SLAM과 센서 수집은 계속 유지하는 것**입니다. 탐색을 일시 중지한다고 해서 Cartographer까지 종료하면 안 됩니다. 로봇팔 작업 중에도 로봇 본체의 위치와 환경 변화는 계속 추적해야 하기 때문입니다.

# **15. 핵심 참고 문헌 및 기술 자료**

이번 설계에서 우선적으로 읽을 자료를 정리하겠습니다.

| 우선순위 | 자료                                                               | 공부할 부분          |
| ---- | ---------------------------------------------------------------- | --------------- |
| 1    | Yamauchi (1997), Frontier-Based Exploration                      | Frontier 검출과 탐색 |
| 2    | Yamauchi et al. (1999), Integrating Exploration and Localization | 탐색과 위치 추정 통합    |
| 3    | Hess et al. (2016), Real-Time Loop Closure in 2D LIDAR SLAM      | Cartographer 원리 |
| 4    | Nav2 Behavior Tree 공식 문서                                         | 주행과 복구          |
| 5    | Nav2 NavigateToPose 공식 문서                                        | Action 연동       |

논문과 공식 자료:

- [Yamauchi 1997 - Frontier-Based Exploration](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf?utm_source=chatgpt.com#page=1)
- [Yamauchi et al. 1999 - Exploration and Localization](https://journals.sagepub.com/doi/10.1177/105971239900700204?utm_source=chatgpt.com)
- [Hess et al. 2016 - Cartographer](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/?utm_source=chatgpt.com)
- [Nav2 Behavior Tree Navigator](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/?utm_source=chatgpt.com)
- [Nav2 NavigateToPose](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/NavigateToPose/?utm_source=chatgpt.com)

참고로 여기서 설계한 Auto SLAM은 위 논문 중 하나에 구현되어 있는 단일 알고리즘이 아닙니다. Frontier Exploration, SLAM, Navigation, 자동 상태 관리 연구를 조합한 프로젝트 아키텍처입니다.

# **16. 최종 권장사항: 어디서부터 시작할 것인가?**

현재 프로젝트는 Cartographer와 Nav2 설정이 이미 존재합니다. 따라서 처음부터 SLAM을 다시 구현할 필요는 없습니다.

제가 권장하는 첫 번째 작업은 다음과 같습니다.

첫 번째 개발 목표

# **M1 + M2 + M3 통합 검증**

**Isaac Sim → Cartographer → Nav2 → diff_drive_controller**

우선 이 순환 구조부터 완성합니다.

**검증 항목**

- Isaac Sim에서 `/scan` 발행
- `/odom` 및 `/tf` 정상 확인
- Cartographer `/map` 발행
- `map → odom` 확인
- Nav2의 AMCL 및 map_server 제외
- Global / Local Costmap 정상 작동
- `/navigate_to_pose` 목표 전달
- `/cmd_vel`을 통한 로봇 이동
- 로봇 이동에 따른 지도 갱신

이것이 성공하면 Frontier Exploration을 구현할 준비가 된 것입니다.

**제가 특히 추천하는 개발 전략은 Frontier 알고리즘부터 작성하지 않는 것입니다.**

먼저 로봇이 목표 좌표 하나를 받아 스스로 이동할 수 있어야 합니다. 그래야 Frontier 알고리즘이 생성한 좌표를 실제 주행으로 검증할 수 있습니다.

그다음 Frontier Detection → Clustering → Goal Selection 순서로 개발하면 됩니다.

최종적으로는 단순한 SLAM 실습이 아니라, **미지의 환경에서 스스로 지도를 만들고 탐색하며 물체 작업까지 수행하는 자율 UGV 시스템**을 완성하는 방향입니다.