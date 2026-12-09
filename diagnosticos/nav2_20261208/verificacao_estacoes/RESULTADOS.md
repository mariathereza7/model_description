# Verificação Nav2: estações, comandos e obstáculos

Ensaios em simulação isolada, com AMCL, mapa salvo, Nav2 e perturbação física
ativos. A pose real do Gazebo foi usada somente para avaliação e limites de
segurança, não como entrada de navegação. Os testes de obstáculos posicionaram
os modelos manualmente; a percepção do Nav2 utilizou o LaserScan, sem usar o
tópico de diagnóstico dos obstáculos como sensor. Não equivalem a uma missão
completa com o gerenciador de obstáculos ativo.

## Estações e rota

As metas foram enviadas sequencialmente e todas retornaram sucesso. Erros de
posição real em metros: AUDIT 0,1761; RACK_B 0,1068; RACK_C 0,0500; RACK_D
0,0979; PACK_B 0,0429; PACK_A 0,0741; RACK_A 0,0548; HOME 0,1506. Foram
percorridos aproximadamente 30,05 m; o monitor Gazebo não registrou contato
com o robô. Obstáculos móveis permaneceram estacionados. A tolerância de
posição configurada no Nav2 é 0,20 m, e a do avaliador é 0,65 m. O limite de
comando é 0,12 m/s; a perturbação pode alterar a velocidade efetiva.

A célula da meta RACK_D está livre no mapa; há células desconhecidas nas suas
proximidades. Um percurso bem-sucedido não significa que o mapa está completo.
Dados: `estacoes.json`, `planos.json` e `contatos_final.json`.

## Publicação concorrente e falha de rota

Um segundo publicador de `/cmd_vel` foi iniciado durante movimento. Após a
descoberta, a saída ao controlador ficou em zero nas 32 amostras observadas;
o deslocamento medido foi 0,0063 m. Após sua remoção, o Nav2 retomou. A
proteção não impede o surgimento do publicador e depende da descoberta DDS.
Uma meta fora do mapa foi abortada após recuperação; o último comando foi zero.
Dados: `concorrencia.json` e `rota_falha.json`.

## Obstáculos

Nos testes de cruzamento, carrinho 1, carrinho 2 e tambor concluíram as metas,
com erros reais de 0,1671, 0,1800 e 0,1881 m, respectivamente, e sem contatos
registrados por monitores ativos. Houve tentativas inconclusivas canceladas por
falha de atualização dos monitores, repetidas com sucesso. Testes adicionais
mantiveram cada obstáculo sobre o trajeto por 8 s simulados antes de movê-lo;
também terminaram sem contatos registrados. Os arquivos JSON preservam as
tentativas, inclusive as canceladas.

Em corredor, dois carrinhos bloquearam a rota por 10 s simulados e depois foram
movidos. A meta foi alcançada com erro real de 0,1654 m e sem contato registrado.
O robô se movimentou durante o bloqueio; o maior intervalo de comando parado
observado foi cerca de 1 s, após o início da liberação. Portanto esse ensaio não
demonstra espera parado até o caminho ficar livre. Dados: `bloqueio_corredor.json`.
As medições dizem respeito apenas aos cenários e trajetórias ensaiados.
