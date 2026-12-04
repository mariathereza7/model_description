# Investigação do contato e da odometria — 02/12/2026

## Método

Mundo livre plano, comandos `/cmd_vel` de 0,2 m/s por 3 s de tempo simulado,
`motion_noise:=false` e `sensor_noise:=false`, com medições de pose real,
odometria e posições das juntas. O avanço é medido relativamente ao frame
inicial de cada fonte. O arco médio das rodas usa os incrementos das duas juntas
multiplicados pelo raio nominal de 0,10 m. Os resultados incluem a acomodação
após o comando zero. Os JSONs contêm cada medição individual.

Quatro medições originais usaram reinicializações independentes; a variante sem
atrito na esfera tem uma inicialização e três avanços sequenciais em piso plano.
A pose nominal foi `(0,0,0)`; as posições efetivas após estabilização variaram.
Portanto, as repetições são evidência de tendência, não comparação estatística
com condições perfeitamente idênticas. A semente de ruído não entra nos comandos.

| Configuração | N | Distância real média | Odometria média | Arco médio das rodas | Odometria − real |
|---|---:|---:|---:|---:|---:|
| URDF original | 4 | 0,33705 m | 0,45827 m | 0,45829 m | +0,12121 m |
| Apenas esfera com mu1=mu2=0 | 3 | 0,60309 m | 0,59333 m | 0,59333 m | −0,00976 m |

Na versão original, as quatro distâncias reais ficaram entre 0,333 e 0,345 m;
as distâncias odométricas ficaram entre 0,451 e 0,467 m. As odometrias e os
arcos de rodas coincidiram dentro de cerca de 0,03 mm por execução. Isso é
consistente com o controlador integrar as rotações de roda e com deslizamento
ou arrasto em contato com o solo; não demonstra erro matemático no controlador.

## Geometria e contatos

- URDF: raio das rodas 0,10 m e centros em y=+0,15 e −0,15 m; controlador:
  raio 0,10 m e separação 0,30 m, multiplicadores 1,0 e `open_loop=false`.
- Eixo de rotação das rodas está alinhado ao eixo dos cilindros após a rotação
  da junta. Isso verifica coerência nominal, não uma calibração dinâmica.
- A esfera de apoio tem raio 0,05 m, centro a 0,05 m da base e junta **fixa**:
  ela não rola independentemente do chassi.
- O tópico nativo de contatos do Gazebo mostrou contatos da esfera e das duas
  rodas com o `ground_plane` no modelo original. Isso confirma contato, mas
  a coleta não quantificou diretamente força de atrito ou velocidade de slip.
- Na variante experimental, apenas `caster_wheel` recebeu `mu1=0` e `mu2=0`;
  a conversão SDF confirmou atrito zero na colisão da esfera. A diferença
  diminuiu muito nas três medições, forte evidência de que o contato da esfera
  fixa contribui para o problema em piso plano.

## Limites e próximos passos

O atrito zero é uma intervenção diagnóstica idealizada, não uma correção já
validada para o projeto. O comportamento em curvas, o warehouse, colisões e
ruído ainda precisam de teste; o modelo de produção não foi alterado. Repetir
com variações de atrito pequenas ou esfera com junta adequada e comparar curvas
antes de escolher uma solução. A divergência anterior no warehouse pode também
ter componentes de colisão com o cenário, não testados neste ensaio.

A variante exata está em `caster_sem_atrito.urdf`; os comandos foram medidos por
`scripts/medir_movimento.py` e os parâmetros de controlador são os arquivos do
workspace. A visualização de contatos usou o tópico nativo do Gazebo
`/gazebo/default/physics/contacts`.
