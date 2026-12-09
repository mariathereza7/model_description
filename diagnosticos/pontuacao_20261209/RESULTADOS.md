# Pontuação e evidências da missão

## Execução 1 — concluída

A simulação já estava em execução ao iniciar a coleta. O log original da árvore
registra `STARTED`, plano inicial aceito, `DYNAMIC_CHANGE`, plano atualizado,
`REPLAN_ACKNOWLEDGED`, confirmação de todas as sete tarefas e
`FINISHED/COMPLETED`. O evento final informa **316,53 s e 28,41/30 pontos**:
planejamento 8,00; eficiência de rota 4,99; operações 8,00; replanejamento
6,00; tempo 1,42. Arquivos: `execucao_1/arvore.log`, `eventos.json`,
`pontuacao_final.json`, `avaliador.log` e logs do Nav2.

Os obstáculos dinâmicos são acionados por STARTED. O robô foi iniciado com
`sensor_noise:=true` e `motion_noise:=true`. Os parâmetros do nó de perturbação
e a descrição ativa foram capturados após a prova em `execucao_1/ruido`; isso
não prova que parâmetros não mudaram durante a prova nem valida estatisticamente
as distribuições dos sensores. Não havia monitor de contato ou rosbag dessa
execução, por isso não é possível afirmar ausência de colisão.

## Execução 2 — repetição nominal, incompleta

Após preservar os logs, o reset do avaliador foi testado. A pose do robô estava
próxima de `(1,87, -7,38)` antes e depois, com deslocamento medido de 0,0050 m;
o reset não levou o modelo a HOME. Detalhes: `reset_avaliador.json`. Para a
repetição o modelo foi reposicionado em HOME, o AMCL recebeu pose inicial e os
costmaps foram limpos. As mesmas configurações nominais de ruído estavam
habilitadas; porém os nós e o gerador aleatório continuaram em execução, e o
estado físico não foi reproduzido exatamente. Portanto a repetição não é
idêntica à primeira.

A árvore registrou STARTED, evento dinâmico, aceitação do novo plano e
reconhecimento, e confirmou T1 e T5. Durante a navegação para RACK_B houve
`Timeout de navegação`; a árvore terminou com código 1, sem concluir T3. Os
dois monitores de contatos estavam atualizando e reportaram zero contatos até
o fim da árvore; isso não prova ausência de outros tipos de falha. O Nav2
registrou atraso na resposta de planejamento e, após a solicitação da árvore,
registrou cancelamento da meta e parada do controlador. Os avisos não são
suficientes para identificar a causa do travamento. O processo
terminou após 346,2 s. Uma consulta aos 360,78 s de prova retornou **22,48/30
parciais**, `finished=false`; não era a pontuação final. O avaliador permaneceu ativo e, após o limite de
600 s, publicou `FINISHED/TIME_LIMIT` com **21,28/30**. Esse evento foi
registrado em `execucao_2/fim_avaliador.json` e `pontuacao_final.json`. Ver `execucao_2/missao.log`,
`eventos.json`, `pontuacao_parcial.txt`, `supervisor.json` e pasta `ruido`.

O rosbag `execucao_2/rosbag` cobre 276,56 s, incluindo início e atualização
dinâmica, mas **terminou antes do timeout**, por motivo não identificado. O
log separado contém o timeout. `rosbag_info.txt` documenta os tópicos e a
duração. A gravação de vídeo do RViz tentou capturar apenas a janela, mas os
quadros resultaram pretos neste ambiente. Não existe vídeo completo válido;
o gerador de replay recusa gerar um vídeo de sucesso a partir de um rosbag que
não contenha o evento FINISHED/COMPLETED.

## Recuperação isolada

O ensaio anterior em `../nav2_20261208/verificacao_estacoes/rota_falha.json`
enviou ao Nav2 uma meta fora do mapa. O servidor tentou recuperações e abortou
com status 6, sem cancelamento do ensaio, com comando final zero. Isso confirma
a parada no cenário isolado; não demonstra retomada automática da missão após
uma tarefa bloqueada ou inacessível.

## Observação sobre a pontuação do avaliador

No código atual do desafio, `/challenge04/get_score` recalcula `elapsed()`
depois de `finished=true`; consultas feitas após o encerramento podem apresentar
um tempo maior e uma pontuação menor que a do evento FINISHED. Para o resultado
final, preservamos o score presente no próprio evento FINISHED e o log do
avaliador, ambos com 28,41 para a execução 1. Não substitua o valor final pela
consulta tardia.
