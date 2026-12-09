# Ensaio Nav2 com tf2 0.25.24

Arena isolada, domínio ROS 99, sem interface gráfica, com mapa
`mapas/mapeamento_20261208_135821/mapa.yaml`, AMCL e perturbação física de
movimento habilitada. `tf2` e `tf2_ros`: 0.25.24. As poses reais do Gazebo
foram usadas somente para medir o resultado e posicionar obstáculos, não como
entrada para o planejamento ou para a localização.

## Meta curta

Meta em `map`: `(2,46, 2,348, -0,1585)`. O cliente recebeu sucesso e confirmou
distância estimada de 0,164 m e erro angular de 0,103 rad. Em amostra próxima
da chegada, a distância da posição real convertida à meta foi 0,109 m; uma
consulta posterior indicou 0,086 m. A tolerância configurada é 0,20 m. O arquivo
`monitor_com_duas_metas.json` também inclui parte do segundo teste e não deve ser
interpretado inteiramente como o primeiro percurso.

## Cancelamento

O primeiro teste expôs que o contexto ROS era encerrado antes da confirmação do
cancelamento. O cliente foi corrigido e, na repetição, `Ctrl+C` recebeu
confirmação de cancelamento do Nav2. O deslocamento real medido após a parada
foi de 0,0076 m em cinco segundos. O cliente foi encerrado com código 130.

## Costmaps e obstáculos

Cada um dos três modelos (`cart_1`, `cart_2` e `drum_1`) foi colocado diante do
robô parado e depois restaurado. Em cada caso o LiDAR detectou o objeto, e a
célula observada nos costmaps local e global passou de 0 para 100 e voltou a 0
após a remoção. Os três arquivos `costmap_*.json` contêm os valores medidos.
Esse teste verifica marcação e limpeza localizadas, não passagem autônoma.

Em outro ensaio, `cart_1` foi movido transversalmente por até cerca de 0,35 m
enquanto o Nav2 tentava uma meta adiante. O robô avançou cerca de 0,54 m; a
menor leitura frontal foi 0,364 m e a menor distância entre centros, 0,742 m.
A meta não foi concluída em 30 s; o teste enviou cancelamento, que foi aceito,
e o último comando observado foi zero. Não houve medição de contatos nesse
ensaio: os números não demonstram ausência de colisão nem passagem segura. As
amostras estão em `obstaculo_movel.json`.

Durante o teste móvel, houve avisos de atraso da árvore de navegação e uma
mensagem de timeout na solicitação de planejamento. Não se deve inferir que a
atualização de tf2 resolveu todas as causas de atraso ou de navegação.

## Contato e ensaio com margem maior

Um ensaio móvel posterior com `cart_2`, com o footprint inicial de
`0,46 × 0,41 m` e velocidade máxima solicitada de 0,18 m/s, foi cancelado pelo
monitor ao atingir sua margem preventiva. O tópico de contatos do Gazebo
registrou um par de contato entre a roda direita e o carrinho; o resumo está em
`contato_cart2_antes_ajuste.txt`. Não se pode considerar esse ensaio seguro.

Como ajuste inicial, o footprint foi aumentado para `0,54 × 0,49 m`, o raio de
inflação para 0,55 m e a velocidade linear máxima solicitada para 0,12 m/s.
A perturbação física pode fazer a velocidade efetiva diferir desse comando.
Nos ensaios móveis com esse ajuste, cada objeto foi movido transversalmente
por até 0,35 m, e todos os cancelamentos foram aceitos:

| Modelo | Resultado | Menor distância entre centros nas amostras | Menor leitura frontal |
|---|---|---:|---:|
| `cart_1` | Cancelado pela margem preventiva do teste | 0,925 m | 0,752 m |
| `cart_2` | Cancelado pelo teste após 30 s | 1,192 m | 0,795 m |
| `drum_1` | Cancelado pela margem preventiva do teste | 0,911 m | 0,696 m |

Essas distâncias são valores amostrados, não uma medição da distância entre as
superfícies. O monitor de contatos na repetição não recebeu mensagens
(`contatos_cart2_margem_inconclusivo.txt`), portanto não se pode concluir que
não houve contato. As metas não foram concluídas e o monitor de segurança
interveio em dois ensaios; passagem e espera seguras continuam não comprovadas.

Após o ajuste, a mesma meta curta foi concluída com distância estimada de
0,195 m e distância real convertida posterior de 0,132 m. Os servidores Nav2
encerraram normalmente com `tf2` 0.25.24; o `gzserver` do ensaio, por sua vez,
precisou ser finalizado separadamente. Validar o footprint e a inflação em
corredores, as demais metas e a segurança com obstáculos móveis continua
necessário.
