# Perfil de ruído previsto para a execução final

Perfil registrado em 02/12/2026. Ainda precisa ser confirmado na execução
efetiva e ajustado caso os ensaios da missão indiquem necessidade.

- Bringup previsto pelo script atualizado: `sensor_noise:=true`,
  `motion_noise:=true` e `caster_frictionless:=true` (atrito zero somente na
  esfera fixa de apoio).
- SLAM: `odom_noise:=false`; odometria e TF `odom → base_link` são publicadas
  pelo controlador diferencial. `odom_noise_node` não integra este perfil.
- Perturbação física: `linear_gain_stddev=0.20`,
  `angular_gain_stddev=0.20`, `angular_drift_per_linear=0.20`, `seed=7`,
  `timeout_sec=0.35`; origem: `config/motion_noise.yaml`.
- LiDAR: ruído gaussiano com média 0 e desvio padrão 0,01 m.
- IMU: desvios padrão 0,002 para orientação, 0,01 para velocidade angular e
  0,02 para aceleração linear, conforme `urdf/robot.urdf`.
- GPS: desvios padrão horizontal 0,5 m e vertical 1,0 m, conforme o URDF.
- Câmera: ruído gaussiano com média 0 e desvio padrão 0,01, conforme o URDF.

Identificadores SHA-256 dos arquivos no momento do registro:

```text
8f6e597e2b01af2c25fbf584b9dc796ea3111aa038a92b08591f29e0525dde57  urdf/robot.urdf
666954b57e66f2f6f7bb087a48fd82907fc84cedb7c54bdfdc9c2078bcb60b5b  config/motion_noise.yaml
a308b23d144b0494ca775bdcee0cf572f8b7bc7d2464794f2bfd6215d86c59a8  config/diff_drive_controller.yaml
```

Os caminhos são relativos a
`src/model_description/model_description/src/meu_robo_control/`. Antes da
entrega, confirme os argumentos e os hashes efetivamente carregados, registre
eventuais alterações e repita os ensaios no galpão. A semente fixa não garante
resultados idênticos se o ritmo ou a sequência de comandos variar.

## Resultado preliminar na arena

Em 02/12/2026, confirmou-se que o nó estava ativo com os desvios linear e de
desvio angular por velocidade configurados em 0,20. Em três avanços curtos de
0,08 m/s por 1,5 s de tempo real, os deslocamentos reais foram 0,0103, 0,0097
e 0,0113 m, enquanto a odometria indicou 0,0609, 0,0611 e 0,0644 m. Ainda não
foi feita comparação controlada em condições equivalentes que valide a
intensidade física efetiva. O perfil permanece preliminar.

## Registro dos parâmetros efetivamente carregados no ensaio de preparação

Em 02/12/2026 às 16:22, foi iniciado um novo ensaio de preparação na arena,
sem iniciar a prova. O nó reportou `enabled=true`, os três desvios em `0.20`,
`seed=7`, `timeout_sec=0.35` e `use_sim_time=true`. A descrição efetivamente
publicada pelo `robot_state_publisher` foi comparada ao URDF com ruído, com o
caminho do pacote resolvido, e coincidiu. Os parâmetros ativos, descrição,
arquivos de origem, hashes e informações dos tópicos estão em
`registros_ruido/ensaio_preliminar_2026-12-02/`.

Isso registra um ensaio preliminar, não a execução final da missão. O URDF
registra os níveis pretendidos dos sensores; a verificação estatística de cada
sensor e a confirmação de como o Gazebo interpreta suas tags continuam
pendentes. Os logs do Gazebo apresentaram avisos de interpretação de tags de
ruído; não é possível concluir somente pelo URDF que todos os níveis foram
aplicados fisicamente.

Para registrar os valores ativos durante o ensaio final, com os nós já em
execução e no mesmo domínio ROS:

```bash
cd ~/ros2_ws
export ROS_LOCALHOST_ONLY=1
./scripts/registrar_ruido.sh registros_ruido/execucao_final
```

Use um diretório ainda inexistente; o script não sobrescreve registros. Compare
`motion_noise_ativo.yaml`, a descrição do robô no dump de parâmetros e os
hashes com este perfil e anote eventuais mudanças e o resultado da missão.

## Alteração posterior do URDF

Em 04/12/2026 a altura do LiDAR foi alterada de 0,19 m para 0,24 m em relação
à base, após identificar retornos laterais do próprio robô. O hash antigo acima
identifica o perfil registrado anteriormente; o SHA-256 atual de `robot.urdf` é
`6f2115ee0747db31366e10eea4ff06e31e6a7f23675182b94014fc911651e475`.
O perfil final deve ser capturado novamente na execução de entrega.

O script de inserção foi posteriormente atualizado para aplicar
`caster_frictionless:=true`. Essa modificação é inserida na descrição do robô
em execução e não altera o arquivo `robot.urdf`; por isso o hash do arquivo de
origem, sozinho, não comprova o atrito ativo. Capture e confira também
`robot_state_publisher_ativo.yaml`. O perfil ainda requer validação no galpão.

## Ensaio anterior com LiDAR traseiro (removido)

O sensor `/rear_lidar_plugin/out` e a ré automática foram removidos. Durante
o ensaio anterior, o URDF declarava desvio padrão de 0,01 m para esse sensor.
O SHA-256 histórico após a inclusão era
`7677dd55192a368333c83058a50d36c3f7b221ad58d87febbe96c1dbf5e57004`.
Os hashes anteriores representam perfis históricos; capture o perfil ativo
novamente no ensaio final. A efetiva aplicação estatística dos ruídos dos
sensores ainda não foi verificada.

O hash do URDF atual após a remoção do sensor é verificado novamente abaixo.

`6f2115ee0747db31366e10eea4ff06e31e6a7f23675182b94014fc911651e475`

## Registro dos ensaios de pontuação

Em 09/12/2026, a configuração do nó de perturbação foi capturada após a
execução concluída e durante a repetição. Em ambas as capturas, `enabled=true`,
`linear_gain_stddev=0.20`, `angular_gain_stddev=0.20`,
`angular_drift_per_linear=0.20`, `seed=7`, `timeout_sec=0.35`,
`nav2_exclusive_guard=true` e `use_sim_time=true`. A descrição ativa do robô e
os hashes também foram salvos em `diagnosticos/pontuacao_20261209/execucao_1/ruido`
e `diagnosticos/pontuacao_20261209/execucao_2/ruido`.

A primeira captura ocorreu após a conclusão, portanto não comprova que nenhum
parâmetro foi alterado durante o percurso. A repetição usou os mesmos nós e
configuração nominal, mas o gerador pseudoaleatório não foi reiniciado e o
estado físico não foi reproduzido exatamente. A primeira prova concluiu 7/7
com 28,41/30; a segunda terminou em timeout com 2/7. Esses registros são de
ensaio, não identificam automaticamente a execução final de entrega. A
interpretação dos ruídos dos sensores pelo Gazebo ainda requer validação
estatística.
