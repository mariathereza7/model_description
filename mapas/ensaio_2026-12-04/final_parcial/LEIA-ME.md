# Captura parcial de mapeamento — 04/12/2026

Esta captura foi salva com a física pausada após explorar o warehouse com
`sensor_noise:=true` e `motion_noise:=true`. Ela é **parcial e não validada para
navegação**: o explorador ficou junto à estante, e não foi demonstrada cobertura
das estações nem fechamento de ciclo. Não usar como mapa final da prova.

- Mundo AWS, branch `ros2`, commit `ee0af733315e78432408c3cd98d378ecee5f767c`.
- Desafio, branch `main`, commit `866d0e0f92c9d7fbb3badd765d699b24f1a9a9b2`.
- `mapa.pgm` e `mapa.yaml`: grade e metadados. Resolução: 0,05 m/célula;
  origem do mapa `[-7.33, -10.8, 0]`, no frame `map`, sem transformação
  comprovada para o `world` das estações.
- `slam_parametros_ativos.yaml`: dump dos parâmetros em execução.
- `grafo.posegraph` e `grafo.data`: grafo serializado pelo SLAM Toolbox;
  `serializacao.txt` registra a resposta de sucesso. A retomada usando esse
  grafo ainda não foi testada.
- `../percurso*.json`: observações da pose real apenas para auditoria da
  cobertura. O explorador não usou esses dados para conduzir o robô.

Em duas amostras de 80 s e uma de 60 s, a menor distância observada à estação
`RACK_B` foi aproximadamente 1,60 m. Nos últimos 40 s da terceira amostra, o
robô ficou perto de `(4.709, -0.590)` no frame do mundo. A tolerância do
avaliador é 0,65 m; esses dados não demonstram chegada a essa estação. Não foi
comprovado fechamento de ciclo. Há perda de precisão da odometria conhecida.
