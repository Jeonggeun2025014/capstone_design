flowchart TD
  A[Start] --> B[초기 이동 및 step = 0]
  B --> C{step < 19?}
  C -- yes --> D[해당 step 이동/회전 수행]
  D --> E[카메라 ON 및 감지 대기]
  E --> F{ID 감지?}
  F -- yes --> G[연속감지 확인 -> ID 저장]
  F -- no --> H{타임아웃(5s) ?}
  H -- yes --> I[조건 충족 시 -1 저장(빈칸)]
  H -- no --> E
  G --> J[step++]
  I --> J
  J --> C
  C -- no --> K[QR 스캔 완료 -> savedIDs -> FSM로 전달]