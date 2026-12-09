# Planejamento e árvore: resultados

## Teste de protocolo com avaliador real

Executado `teste_protocolo.py` em domínio ROS isolado. O avaliador do desafio
foi real; localização, mapa, LiDAR, pose do robô e servidor da ação Nav2 foram
simulados. A prova inicial foi iniciada e o plano T1, T5, T3, T2, T4 foi aceito
com cobertura, precedência e razão de eficiência iguais a 1,0. Cada tarefa
recebeu `NAVIGATION_REQUESTED`, `ARRIVED` e `TASK_COMPLETED`; as cinco ficaram
concluídas. O servidor simulado moveu instantaneamente a pose entre estações;
o resultado não comprova navegação física nem conclusão da missão dinâmica.
Log: `protocolo_simulado.log`. O planejador também passou em testes de custo
mínimo, dependências, tarefas já concluídas, erros de entrada e conversão de
frames.

## Gazebo e Nav2 reais

Em domínio isolado, com mapa padrão, AMCL, LiDAR e perturbação ativos, o
avaliador aceitou a mesma ordem inicial e informou eficiência de 0,996. A árvore
solicitou navegação para RACK_A. O avaliador emitiu ARRIVED a 0,644 m, mas o
Nav2 ainda não havia declarado sucesso, portanto a tarefa não foi concluída.
Aos 45 s ocorreu DYNAMIC_CHANGE: a árvore solicitou cancelamento e o Nav2
registrou que cancelou a meta e parou o robô. O replanejamento ainda não está
implementado. Log da árvore: `ensaio_gazebo.log`; informações de cancelamento
foram conferidas nos logs do Nav2 durante o teste.

## Ensaios de falha

`teste_falhas.py` executou o avaliador real com Nav2 e sensores simulados,
separadamente para meta rejeitada, meta abortada, timeout de navegação, cancelamento, JSON
inválido de evento, JSON inválido de missão, aceite tardio da meta após timeout, sucesso do Nav2 sem `ARRIVED` e
falta de confirmação após `complete`. Todos os nove casos terminaram em FAILED
sem tarefa concluída indevidamente. Nos casos de timeout, aceite tardio, cancelamento e JSON
de evento inválido, o servidor de ação simulado recebeu o cancelamento. No caso
de confirmação ausente, `complete` foi enviado uma vez e a tarefa permaneceu
pendente. Os arquivos `falha_*.log` preservam os resultados individuais.

O replanejamento e a operação com os obstáculos em movimento ainda precisam ser
validados em Gazebo. Os ensaios simulados não demonstram segurança física.


## Tentativa física da missão inicial com gerenciador de obstáculos

Foi usado o avaliador real com `dynamic_event_delay_sec=550.0` apenas no ensaio,
para isolar a missão inicial. No desafio normal esse atraso continua em 45 s.
O gerenciador de obstáculos estava ativo: os carrinhos começaram a se mover no
evento STARTED, independentemente do atraso da mudança de tarefas. O robô usou
AMCL, Nav2, LiDAR e ruído. O plano inicial foi aceito com razão de eficiência
0,993. O avaliador confirmou, nessa ordem, T1, T5 e T3.

Durante a navegação para PACK_A, aproximadamente 250 s após iniciar o ensaio,
o Gazebo registrou contato entre `meu_robo::base_link::base_link_collision` e
`challenge04_dynamic_cart_1::body::lidar_collision`. O monitor encerrou a árvore
com SIGINT; o Nav2 confirmou o cancelamento. T2 e T4 não foram concluídas.
A localização monitorada próximo ao contato apresentava erro aproximado de
0,15 m em relação à pose do Gazebo, segundo a calibração world/map; a medição
por si só não identifica a causa do contato. O monitor de localização foi
iniciado depois da primeira parte do percurso. Essa tentativa não demonstra
missão física completa nem segurança com obstáculos móveis.

Evidências: `ensaio_inicial_fisico.log`, `ensaio_inicial_fisico_resultado.json`,
`contato_fisico.jsonl` e `localizacao_fisica.jsonl`. Os contatos foram
registrados pelo Gazebo somente para monitoração do ensaio; a navegação não
usou a pose nem o tópico de diagnóstico dos obstáculos como sensor.
