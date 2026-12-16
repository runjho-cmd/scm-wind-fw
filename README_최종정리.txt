========================================================================
DCU-500W SCM-WIND 펌웨어 최종 정리본 (Ver 7.061)
========================================================================

[1] 프로젝트 구성
- main.c / main.h              : 메인 루프, 30ms 고속 풍향 샘플링(16.7Hz), 250ms 풍속/Gust 처리
- MCP3426_WDD.c / MCP3426_WDD.h: MCP3426 14-bit 60 SPS 고속 읽기 및 양방향 오픈각 경계 필터
- ETC_Define.h                 : DCU-500W 통신 프로토콜(53B 수신 / 46B 응답, 1바이트 패킹) 및 버전(7.061)
- uart.c / uart.h              : RS-232/485 인터럽트 통신 버퍼 (volatile 보강)
- External_INT.c / .h          : 풍속 펄스 외부 인터럽트 처리
- stm32f10x_it.c / .h          : STM32F10x 인터럽트 핸들러
- stm32f10x_conf.h             : 표준 드라이버 설정 헤더
- startup_stm32f10x_md.s       : ARM GCC용 스타트업 코드
- stm32f10x_md.ld              : 링커 스크립트 (Flash 끝 1KB 0x0800FC00 교정/ID 영역 보존)
- Makefile                     : ARM GCC 빌드 스크립트 (-O0, SCM-WIND_Ver7.061.hex/.bin 생성)
- Libraries/                   : STM32F10x CMSIS 및 StdPeriph Driver (외부 다운로드 불필요)
- .github/workflows/main.yml   : GitHub Actions 자동 빌드 워크플로우 (base64 제거된 표준본)

[2] 원본(Ver 7.054) 대비 주요 변경 사항
1. 통신 프로토콜 및 GCC 빌드 안정화
   - ETC_Define.h 패킷 크기 원본 일치 (ClientCmdProtocol_u 53B, ClientAckProtocol_u 46B)
   - 스타트업/링커 스크립트(스택 위치, SystemInit 1회 호출) 및 -O0 옵션 적용
   - FactorySet() 4채널 배열 경계 초과(RAM 침범) 버그 수정
2. 풍향 측정 고속화 (2Hz -> 16.7Hz)
   - MCP3426 14-bit 60 SPS(16.7ms 변환) + 30ms 교대 리드(채널당 60ms)
   - << 2 스케일링으로 기존 Flash 16-bit 교정 테이블과 100% 호환 (재교정 불필요)
3. RM Young 05103 / 05106 오픈각 경계 난수 차단 및 0도 구간 최소화
   - 하단 0도 경계: 진입 <= 0.3도, 해제 > 0.5도 (2샘플 0.12초 확인)
   - 정방향(CW): 356~357도 피크까지 정상 표시 후 피크 대비 0.8도 하강 시 즉시 0.0도 잠금
   - 역방향(CCW): 276~354.9도 접촉저항 상승 난수 차단, 355.0도 이상 정점 안착 시 즉시 추적
   - 교정 모드(SET_PIN == _ON): 필터 비활성화, 기존 원시 AD 평균 방식 유지

[3] GitHub 저장소 최종 정리 방법
1. 이 ZIP 파일의 압축을 풉니다.
2. GitHub 저장소 첫 화면(<> Code)에서 'Add file' -> 'Upload files'를 클릭합니다.
3. 압축 푼 폴더의 소스 파일들과 'Libraries' 폴더를 모두 드래그해 업로드하고 'Commit changes'를 누릅니다.
4. '.github/workflows/main.yml' 파일은 이 ZIP 안의 'main.yml' 내용(base64 없는 짧은 표준본)으로
   덮어쓰기 저장하면 이후부터는 C 파일만 수정해도 자동으로 빌드됩니다.
