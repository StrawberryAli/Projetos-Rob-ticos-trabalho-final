Pré-requisitos
- Container Docker ros2_lyrical em execução.
- CoppeliaSim aberto com a cena do robô (trabalhoFinal.ttt).
- Quatro terminais abertos (todos com o ambiente ROS 2 carregado). 
Passo a Passo 
Passo 1: Preparar os terminais
    Em todos os quatro terminais, execute: 
        docker exec-it ros2_lyrical bash 
        source /root/env.sh 
        export PYTHONPATH=$PYTHONPATH:/root/coppelia_env/lib/python3.14/site-packages 
Passo 2: Iniciar o CoppeliaSim (Terminal 1) 
    Se o CoppeliaSim ainda não estiver aberto, inicie-o a partir do Terminal 1: 
        /home/ana/CoppeliaSim/coppeliaSim.sh 
    Abra a cena trabalhoFinal.ttt e clique em Play (iniciar simulação). 
Passo 3: Rodar o nódecontrole (Terminal 2) 
        ros2 run meu_controle_ros controle_robo 
    O log deve mostrar: Odometria pelas rodas iniciada. Ruído: False. 
Passo 4: Rodar o nódesonares (Terminal 3) 
        ros2 run meu_controle_ros sonares 
    O log deve mostrar: Nó de sonares iniciado (frontal e traseiro). 
Passo 5: Verificar os tópicos (Terminal 4) 
    ros2 topic list 
    Devem aparecer: /odom,/odom/erro,/sonar/frontal,/sonar/traseiro,/sonar/pontos_base, /sonar/pontos_odom, /cmd_vel, /tf e /tf_static. 
Passo6: Testar o comando e a odometria 
    No Terminal 4, publique um comando para o robô andar para frente: 
        ros2 topic pub--once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}" 
    Verifique a odometria: 
        ros2 topic echo /odom--once 
    Verifique o erro: 
        ros2 topic echo /odom/erro--once 
    Pare o robô: 
        ros2 topic pub--once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" 
Passo 7: Testar os sonares 
    Aproxime um cubo(respondable edetectable)do sensor frontal e verifique: 
    ros2 topic echo /sonar/frontal--once 
    O campo range deve mostrar a distância até o cubo (ex.: 0.15 para 15 cm). 
Passo 8: Verificar a árvore de TF 
    No Terminal 4: 
        ros2 run tf2_tools view_frames 
    O PDF gerado deve mostrar
        odom→base_link→sonar_frontal_linkesonar_traseiro_link. 6
Passo 9: Visualizar no RViz (opcional) 
    No Terminal 4: 
        rviz2 
    Adicione PointCloud2 para /sonar/pontos_base e /sonar/pontos_odom, e Range para os sonares. Configure o Decay Time para acumular os pontos. 
Passo 10: Gravar um bag(opcional) 
    No Terminal 4: 
        ros2 bag record-o teste--topics /odom /odom/erro 
    Publique comandos no /cmd_vel, depois pare a gravação com Ctrl+C.