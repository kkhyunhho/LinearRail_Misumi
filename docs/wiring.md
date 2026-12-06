# E-RME30 · E-RBM12-M 배선도

Windows로 MISUMI 리니어 모터 1축을 시험하는 구성이다. EtherCAT은 Windows를 마스터로 사용한다. 이 문서의 배선으로 리니어 레일이 정상 동작하고, CN1 7·8·9번 센서 신호가 입력되는 것을 확인했다.

## 구성 부품

| 기호 | 부품 | 모델 | 사양 |
|---|---|---|---|
| QF | 배선용 차단기 | LS산전 BK63H-2P-C4A-10KA | 2극, C 특성, 4 A, 차단용량 10 kA |
| NF | 노이즈 필터 | 운영 WYFS06TD | 단상, 6 A |
| PSU | 직류변환기(SMPS) | Mean Well MDR-60-24 | 입력 AC, 출력 24 V DC 60 W |
| DRV | 리니어 모터 드라이버 | MISUMI E-RME30 | 단상 AC 220 V |
| ACT | 리니어 액추에이터 | MISUMI E-RBM12-M-1560-ME30-C3 | 모터 동력·엔코더 케이블 일체 |
| FL | 정방향 리밋 센서 | — | 3선식, 신호선 하양 |
| RL | 역방향 리밋 센서 | — | 3선식, 신호선 하양 |
| HS | 홈 스위치 | — | 3선식, 신호선 검정 |

## 전원부 연결도

단상 AC 220 V 전원은 L, N, PE 세 선으로 들어온다. L과 N은 두 갈래로 나뉜다. 한 갈래는 차단기와 노이즈 필터를 거쳐 드라이버 X1로 가고, 다른 갈래는 SMPS 입력으로 바로 간다. PE는 노이즈 필터 ⏚, SMPS FG, 드라이버 접지 단자의 세 갈래로 나뉜다. 전자접촉기는 없다.

```mermaid
flowchart LR
    subgraph SRC["단상 AC 220 V"]
        S_L["L"]
        S_N["N"]
        S_PE["PE"]
    end
    subgraph QF["QF · BK63H-2P-C4A-10KA"]
        QF1["1"] -.- QF2["2"]
        QF3["3"] -.- QF4["4"]
    end
    subgraph NF["NF · WYFS06TD"]
        NF1["1"] -.- NF3["3"]
        NF2["2"] -.- NF4["4"]
        NF_E["⏚"]
    end
    subgraph PSU["PSU · MDR-60-24"]
        P_L["L"]
        P_N["N"]
        P_FG["⏚ FG"]
    end
    subgraph DRV["DRV · E-RME30"]
        D_L1C["X1 · L1C"]
        D_L1["X1 · L1"]
        D_L2C["X1 · L2C"]
        D_L2["X1 · L2"]
        D_PE["접지 단자"]
    end
    S_L -->|"L"| QF1
    S_N -->|"N"| QF3
    QF2 -->|"L"| NF1
    QF4 -->|"N"| NF2
    NF3 -->|"L"| D_L1C
    NF3 -->|"L"| D_L1
    NF4 -->|"N"| D_L2C
    NF4 -->|"N"| D_L2
    S_L -->|"L"| P_L
    S_N -->|"N"| P_N
    S_PE -->|"PE"| NF_E
    S_PE -->|"PE"| P_FG
    S_PE -->|"PE"| D_PE
```

점선은 부품 내부 경로이다.

## 센서 I/O 연결도

SMPS 24 V 출력은 CN1 입력 공통단과 세 센서의 전원으로 쓴다. +V는 CN1 6번(DI-COM)과 각 센서의 Live선에, −V는 각 센서의 N선에 연결된다. 센서 신호선은 CN1 7·8·9번(DI2·DI3·DI4)에 연결된다.

```mermaid
flowchart LR
    subgraph PSU["PSU · MDR-60-24"]
        P_V["+V"]
        P_0["−V"]
    end
    subgraph SEN["센서"]
        FL["FL · Live / N / 신호(하양)"]
        RL["RL · Live / N / 신호(하양)"]
        HS["HS · Live / N / 신호(검정)"]
    end
    subgraph CN1["DRV · CN1"]
        C6["6 · DI-COM"]
        C7["7 · DI2 POT"]
        C8["8 · DI3 NOT"]
        C9["9 · DI4 HOME-SWITCH"]
    end
    P_V -->|"+24 V"| C6
    P_V -->|"Live"| FL
    P_V -->|"Live"| RL
    P_V -->|"Live"| HS
    P_0 -->|"N"| FL
    P_0 -->|"N"| RL
    P_0 -->|"N"| HS
    FL -->|"하양"| C7
    RL -->|"하양"| C8
    HS -->|"검정"| C9
```

## 모터·통신부 연결도

```mermaid
flowchart LR
    subgraph PC["Windows"]
        PC_LAN["유선 LAN"]
        PC_USB["USB"]
    end
    subgraph DRV["DRV · E-RME30"]
        D_CN3["CN3 IN"]
        D_TC["Type-C"]
        D_X2["X2 · U, V, W, PE"]
        D_CN7["CN7"]
    end
    subgraph ACT["ACT · E-RBM12-M"]
        A_M["모터 케이블 · M1, M2, M3, PE"]
        A_ENC["엔코더 케이블"]
    end
    PC_LAN ---|"EtherCAT"| D_CN3
    PC_USB ---|"EDrive 시운전"| D_TC
    D_X2 ---|"모터 동력"| A_M
    D_CN7 ---|"엔코더"| A_ENC
```

## 장치별 단자 결선표

### QF · 차단기 BK63H-2P-C4A-10KA

| 단자 | 연결 대상 | 선 |
|---|---|---|
| 1 (전원측) | 단상 AC 220 V · L | L |
| 3 (전원측) | 단상 AC 220 V · N | N |
| 2 (부하측) | NF · 1 | L |
| 4 (부하측) | NF · 2 | N |

### NF · 노이즈 필터 WYFS06TD

| 단자 | 연결 대상 | 선 |
|---|---|---|
| 1 (입력) | QF · 2 | L |
| 2 (입력) | QF · 4 | N |
| 3 (출력) | DRV X1 · L1C, DRV X1 · L1 | L |
| 4 (출력) | DRV X1 · L2C, DRV X1 · L2 | N |
| ⏚ | 단상 AC 220 V · PE | PE |

### PSU · 직류변환기 MDR-60-24

| 단자 | 연결 대상 | 선 |
|---|---|---|
| L | 단상 AC 220 V · L (차단기 앞 분기) | L |
| N | 단상 AC 220 V · N (차단기 앞 분기) | N |
| ⏚ FG | 단상 AC 220 V · PE | PE |
| +V | DRV CN1 · 6, FL · Live, RL · Live, HS · Live | +24 V |
| −V | FL · N, RL · N, HS · N | 0 V |

### DRV · 드라이버 E-RME30

| 단자 | 연결 대상 | 선 |
|---|---|---|
| X1 · L1C | NF · 3 | L (제어전원) |
| X1 · L2C | NF · 4 | N (제어전원) |
| X1 · L1 | NF · 3 | L (주전원) |
| X1 · L2 | NF · 4 | N (주전원) |
| X1 · L3, P+, N | 미연결 | 단상 구성에서 사용하지 않음 |
| X1 · B1–B2 | 서로 단락 (출하 상태) | 내장 회생저항 사용 |
| 접지 단자 | 단상 AC 220 V · PE | PE |
| X2 · U | ACT 모터 케이블 · M1 | 모터 U상 |
| X2 · V | ACT 모터 케이블 · M2 | 모터 V상 |
| X2 · W | ACT 모터 케이블 · M3 | 모터 W상 |
| X2 · PE | ACT 모터 케이블 · PE | 모터 보호접지 |
| CN1 · 6 (DI-COM) | PSU · +V | +24 V |
| CN1 · 7 (DI2 POT) | FL · 신호선(하양) | 정방향 구동 금지 |
| CN1 · 8 (DI3 NOT) | RL · 신호선(하양) | 역방향 구동 금지 |
| CN1 · 9 (DI4 HOME-SWITCH) | HS · 신호선(검정) | 원점 입력 |
| CN7 | ACT 엔코더 케이블 | 엔코더 피드백 |
| CN3 IN | 노트북 유선 LAN | EtherCAT 1축 직결 |
| CN4 OUT | 미연결 | 후속 장치 연결용 |
| Type-C | 노트북 USB | EDrive 시운전 |

### 센서 FL · RL · HS

| 센서 | Live선 | N선 | 신호선 |
|---|---|---|---|
| FL | PSU · +V | PSU · −V | 하양 → DRV CN1 · 7 |
| RL | PSU · +V | PSU · −V | 하양 → DRV CN1 · 8 |
| HS | PSU · +V | PSU · −V | 검정 → DRV CN1 · 9 |

### 보호접지 분기

| 시작 | 분기 | 도착 |
|---|---|---|
| 단상 AC 220 V · PE | 1 | NF · ⏚ |
| 단상 AC 220 V · PE | 2 | PSU · ⏚ FG |
| 단상 AC 220 V · PE | 3 | DRV · 접지 단자 |
| DRV · X2 PE | — | ACT 모터 케이블 · PE |

## 참고 사항

- 차단기 단자 번호(1·3 전원측, 2·4 부하측)는 일반 표기를 썼다.
- SMPS는 차단기 앞에서 분기하므로 차단기를 내려도 24 V 전원과 센서는 꺼지지 않는다.
- DI-COM에 +24 V를 넣는 공통양극 결선이다(매뉴얼 46쪽).
- 드라이버 매뉴얼 25·33쪽은 드라이버 고장 시 주전원 L1·L2를 차단하는 전자접촉기를 권장한다. 현재 구성에는 없다.

## 도면 기준

드라이버 단자는 MISUMI **E-RME 시리즈 사용설명서 Ver. 1.0** 기준이다. 시스템 구성과 전원 결선은 26–27쪽 그림 3-1·3-2, 단자 배열은 28–30쪽, 단상 결선 예는 33쪽, 모터선 라벨은 35쪽, EtherCAT은 39쪽, 엔코더는 42쪽, CN1 입력 회로는 45–46쪽을 참조한다. 부품 모델은 한국미스미 견적서(2026-09-12) 기준이다. 전원 회로를 시공하거나 변경할 때는 차단기·접촉기 정격, 전선 규격, 비상정지 회로가 포함된 현장 전기도면을 사용한다.

현물 대조 후 변경한 단자의 양쪽 라벨을 같은 커밋에서 수정한다. USB 시운전, EtherCAT 장치 검색, EtherCAT 이동 시험은 각각 확인한 결과만 기록한다.
