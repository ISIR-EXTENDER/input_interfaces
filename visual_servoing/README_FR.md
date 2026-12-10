# Visual servoing

Présentation de l'interface de contrôle visuel du projet EXTENDER.

Mis à jour le : 19/10/2026

Prérequis :
* Caméra USB ou intégrée (visible avec `ls /dev/video`)
* Ubuntu 24.04
* ROS2 Jazzy
* Packages du projet EXTENDER ISIR :
  * `/tools/extender_msgs`
  * `/tools/apriltag_detector`
  * `bloom` (facultatif)
* votre propre package publiant sur les topics suivants :
  * "visual_servoing: clear" => `/ui/visual_servoing/clear` `Type: std_msgs/msg/String`
  * "visual_servoing: On" => `/ui/visual_servoing/on` `Type: std_msgs/msg/Bool`
  * "visual_servoing: save" => `/ui/visual_servoing/save`  `Type : std_msgs/msg/String`

<img src="doc/illustration.png" alt="illustration" width="800"/>

Packages :
* `apriltag`  used (v3) : https://github.com/AprilRobotics/apriltag

  | Package | Version | Rôle |
  | :---: | :---: | :---: |
  | ros-jazzy-apriltag | 3.4.5	| AprilTag Library |
  | ros-jazzy-apriltag-ros | 3.4.0	| Wrapper ROS 2 |
  | ros-jazzy-apriltag-msgs	| 2.0.2	| Definitions of ROS 2 Messages |

  *Par rapport aux versions précédentes, Apriltag3 offre une détection plus rapide et une plus grande robustesse, tout en réduisant les faux positifs.*

## Installation
Dans le cadre du projet Extender à l'ISIR, tous les packages nécessaires sont installés via "extender_workspace". Toutefois, si ce n'est pas le cas ou si vous souhaitez utiliser « visual_servoing » pour votre propre projet, voici les liens pour télécharger et cloner tous les packages nécessaires :

[visual_servoing](https://github.com/ISIR-EXTENDER/input_interfaces) package: <https://github.com/ISIR-EXTENDER/input_interfaces.git>

[“apriltag_detector”](https://github.com/ISIR-EXTENDER/tools/tree/main/apriltag_detector) and [“extender_msgs”](https://github.com/ISIR-EXTENDER/tools/tree/main/extender_msgs) packages: <https://github.com/ISIR-EXTENDER/tools.git>

*Option :*

[bloom](https://github.com/ISIR-EXTENDER/bloom) package: <https://github.com/ISIR-EXTENDER/bloom.git>

Lignes de commande : 
```bash
cd ~/workspace_ws/src/
git clone https://github.com/ISIR-EXTENDER/input_interfaces
git clone https://github.com/ISIR-EXTENDER/tools.git
```
*Option :*
```bash
git clone https://github.com/ISIR-EXTENDER/bloom.git
```
Faites un rebuild de votre espace de travail ROS2 :
```bash
cd ~/workspace_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select apriltag_detector extender_msgs visual_servoing hand_eye_calibration
```
Vous devriez avoir cette architecture :
```bash
# HOST ~
# your_workspace/
# ├── some other folders
# └── src
#     ├── input_interfaces
#         └── visual_servoing
#     └── tools
#         ├── extender_msgs
#         └── apriltag_detector
```
## Architecture

<img src="doc/architecture.png" alt="architecture" width="1000"/>

*Légende:*
* "hand_eye_calibration" = package utilisé pour estimer la transformation de la caméra par rapport au système de coordonnées du préhenseur

* “usb_cam” = un nœud qui renvoie le flux vidéo d'une caméra USB via deux topics ("camera_info" et "image_raw") `ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0`

* “kinova_vision” = un nœud qui renvoie le flux vidéo d'une caméra USB via deux sujets ("camera_info" et "image_raw")
`ros2 launch kinova_vision kinova_vision.launch.py`

* "cartesian_manager" = votre nœud contrôleur ; cette fonction renvoie l'arbre de transformation (TF), y compris les coordonnées de l'effecteur terminal par rapport à la base du robot

* "/input_interface/bloom" = l'interface web utilisée ici permet de publier sur trois topics, représentées par des boutons. Vous pouvez utiliser votre propre interface pour publier sur ces trois mêmes topics.

## Configuration
La phase de configuration vous permet de définir toutes les informations dont le robot a besoin pour effectuer l'action d'asservissement visuel souhaitée. Cela comprend :

* dans “apriltag_detector”:
  * la taille de l'AprilTag
  * le numéro de la caméra utilisée
  * le type de flux vidéo utilisé (open_cv, usb_cam, kinova_vision)
* dans “visual_servoing”:
  * le type de caméra utilisé (camera_usb, camera_kinova)
  * le type de robot utilisé (kinova, explorer)
  * la transformation entre le repère de la pince et celui de la caméra
  * l'enregistrement de la ou des positions de l'AprilTag par rapport à l'objet manipulé
* la ou les positions du servomoteur que le robot doit atteindre par rapport à l'objet marqué.

### a/ Configuration de l'appareil (configuration à réaliser une seule fois)
Tout d'abord, vous pouvez préciser le type de caméra et de robot utilisés.
Cela vous permet de sélectionner le fichier "YAML" adapté à la transformation entre la pince du robot et la caméra.

Les fichiers de configuration sont nommés comme suit :
`handeye_tf_<robot_type>_<camera_type>.yaml`

Voici quelques exemples de noms de fichiers dont le titre mentionne le type de caméra et le type de robot :
* `handeye_tf_explorer_camera_usb.yaml`
* `handeye_tf_kinova_camera_kinova.yaml`
* `handeye_tf_kinova_camera_usb.yaml`

Ainsi, pour obtenir le fichier de configuration adéquat, nous devons préciser le type de caméra et le type de robot dans le package `visual_servoing` : 
`~/workspace_ws/src/input_interfaces/visual_servoing/config/visual_servoing.yaml`
```yaml
visual_servoing:
  ros__parameters:
    camera_type: <to_complet>
    robot_type: <to_complet>
```
Voici quelques exemples de types de caméras pouvant être spécifiés :
| USB camera | Kinova camera | Realsense D435i | OAK-D |
| :---: | :---: | :---: | :---: |
| <img src="doc/logitech_c920_hd.png" alt="logitech_c920_hd" width="200"/> | <img src="doc/kinova_vision.png" alt="camera_kinova" width="200"/> | <img src="doc/realsense_d435i.png" alt="realsense_d435i" width="200"/> | <img src="doc/oak_d.png" alt="oak_d" width="200"/> |
| `camera_type: "camera_usb"` | `camera_type: "camera_kinova"` | `camera_type: "camera_realsense_d435i"` | `camera_type: "camera_oak_d"` |

Voici quelques exemples de types de robots pouvant être spécifiés :
| Kinova gen3 7dof | Explorer |
| :---: | :---: |
| <img src="doc/kinova_gen3.png" alt="kinova_gen3" width="200"/> | <img src="doc/explorer.png" alt="explorer" width="200"/> |
| `robot_type: “kinova”` | `robot_type: “explorer”` |

Cette fois-ci, dans le package `tools/apriltag_detector`, vous devez également préciser le type de flux vidéo à traiter :

`~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`
```yaml
apriltag_detector:
   ros__parameters:
      video_flow_by: <to_complet>
      camera_id: <to_complet>
```

| USB camera ROS node | Kinova Vision ROS node | Open CV |
| :---: | :---: | :---: |
| <img src="doc/logitech_c920_hd.png" alt="logitech_c920_hd" width="200"/> | <img src="doc/kinova_vision.png" alt="kinova_vision" width="200"/> | <img src="doc/logitech_c920_hd.png" alt="logitech_c920_hd" width="200"/> |
| `video_flow_by: “usb_cam”` | `video_flow_by: "kinova_vision"` | `video_flow_by: "open_cv"` |

Vous avez ici deux possibilités :
* via un nœud ROS :

  Dans ce cas, lancez le nœud dans un terminal qui publie les sujets `« /camera_info »` et `« /info_raw »` provenant de notre caméra.
  Par exemple :
    * pour `video_flow_by: “kinova_vision”`:
      ```bash
      ros2 launch kinova_vision kinova_vision.launch.py
      ```
    * pour `video_flow_by: “usb_cam”`:
      ```bash
      ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
      ```
  Les rubriques « /camera_info » et « /info_raw » actuellement utilisées sont les suivantes :
  ```yaml
  apriltag_detector:
     ros__parameters:
        …
        topic_kinova_vision_camera_info: “/camera/color/camera_info”
        topic_kinova_vision_image_raw: “/camera/color/image_raw”
        topic_usb_cam_camera_info: “/camera_info”
        topic_usb_cam_image_raw: “/image_raw”
  ```
  Avec "usb_cam", vous devrez également générer un fichier d'étalonnage pour la caméra que vous utilisez.
  Vérifiez si vous disposez déjà d'un fichier d'étalonnage pour votre caméra dans `/home/<nom_utilisateur>/.ros/camera_info`. S'il n'y en a pas, ou s'il correspond à une autre caméra, vous devrez étalonner votre caméra.
  
  Pour ce faire, vous devrez imprimer le motif en damier qui se trouve dans le dossier `src/input_interfaces/visual_servoing/doc/checkerboard_camera_calibration.pdf`.
  
  Voici la procédure de calibration :
    1. Installer `camera_calibration` : 
          ```bash
          sudo apt install ros-jazzy-camera-calibration
          ```
    2. Si ce n'est pas déjà fait, ouvrez un terminal et saisissez "usb_cam", suivi du numéro de la caméra `/dev/video*` que vous utilisez :
          ```bash
          ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
          ```
          Vous pouvez afficher la liste de tous les périphériques vidéo disponibles à l'aide de la commande `ls /dev/video*`.
    3. Dans un deuxième terminal, lancez l'outil de calibration :
          ```bash
          ros2 run camera_calibration cameracalibrator \
          --size 7x11 \
          --square 0.020 \
          --camera_name default_cam \
          --ros-args \
          -r image:=/image_raw \
          -r camera/set_camera_info:=/usb_cam/set_camera_info
          ```
    4. Utilisez le motif en damier que vous avez imprimé précédemment ; vous devriez voir apparaître des lignes multicolores dans le viseur de l'appareil photo à l'écran.
    <img src="doc/camera_calibration.png" alt="camera_calibration" width="600"/>

        Placez le damier dans le champ de la caméra de manière à ce que les quatre jauges "X", "Y", "Size" et "Skew" soient toutes vertes. Une fois cette opération effectuée, cliquez sur "CALIBRATE", "SAVE", puis sur "COMMIT".
    5. Vérifiez que `/camera_info` renvoie des valeurs différentes de zéro (il est normal qu'il y ait des zéros à certains endroits, mais il ne devrait pas y en avoir partout) :
        ```bash
        ros2 topic echo /camera_info --once
        ```

* via Open CV `video_flow_by: “open_cv”` :

  Dans ce cas, vous devez indiquer le numéro de la caméra que vous utilisez dans le fichier de configuration `apriltag_detector`.
  Pour afficher les flux vidéo disponibles, exécutez la commande suivante dans un terminal :
  ```bash
  ~$ ls /dev/video*
  ```
  Vous devriez obtenir un résultat similaire à la ligne ci-dessous :
  ```bash
  /dev/video0  /dev/video1
  ```

  Si plusieurs caméras sont connectées à votre système, répétez la procédure après avoir débranché la caméra que vous souhaitez utiliser pour la détection d'Apriltag.
  Cela vous permettra d'identifier l'identifiant `/dev/video` utilisé par la caméra.
  Il est possible que deux entrées `/dev/video` soient utilisées par la même caméra. Dans ce cas, testez l'une puis l'autre si vous rencontrez une erreur lors de la lecture du flux de la caméra au lancement d'apriltag_detector.

  Une fois que vous avez identifié le flux utilisé par votre caméra, saisissez le numéro de ce flux dans le fichier de configuration `apriltag_detector` :
  `~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`

  Voici un exemple :
  
  ```yaml
  apriltag_detector:
     ros__parameters:
        video_flow_by: “open_cv”
        camera_id: 0  // Dans cet exemple, si le flux provient de /dev/video0, on renseigne donc « 0 »
  ```
### b/ Calcul de la transformation entre le repère de la pince et celui de la caméra du robot (calibration à réaliser une seule fois)

Un module de calibrage nommé `hand_eye_calibration` (stocké dans `/tools/ros_handeye_calibration`) vous permet de saisir les informations nécessaires pour effectuer la transformation entre le repère de la caméra et celui de la pince du robot.

Ce module utilise l'arborescence TF pour estimer la transformation entre le repère de la caméra et celui du préhenseur. Pour ce faire, il a besoin de connaître les noms des repères utilisés dans l'arborescence de transformation :

* le repère de la caméra (`"camera_link"`)
* le repère de la base du robot (`"base_link"`)
* le repère de la pince (`"end_effector_link"` or `"tool0"`)

Vous devez également indiquer l'identifiant du tag (par exemple : `"tag_0"`) que vous utiliserez pour l'opération.

Vous devez également indiquer l'ID et la taille du tag dans le fichier `~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`.
Par exemple, pour un tag dont l'ID est "0" et la taille "0,075" mètre :
  ```yaml
  apriltag_detector:
    ros__parameters:
      tag_sizes:
        “0”: 0.075
  ```

Pour définir ces informations, configurez le fichier d'exécution spécifique au couple robot/caméra que vous utilisez :
* Emplacement du fichier :
`~/workspace_ws/src/ros2_handeye_calibration/launch/calibration_<robot_name>_<camera_name>.launch.py`
* Exemple de configuration :
  ```python
  tracking_base_frame = DeclareLaunchArgument('tracking_base_frame', default_value="camera_link", description="e.g. camera frame")
  tracking_marker_frame = DeclareLaunchArgument('tracking_marker_frame', default_value="tag_0")
  robot_base_frame = DeclareLaunchArgument('robot_base_frame', default_value="base_link")
  robot_effector_frame = DeclareLaunchArgument('robot_effector_frame', default_value="tool0")
  calibration_type = DeclareLaunchArgument('calibration_type', default_value="eye-in-hand", description="Options are eye-in-hand or eye-on-base")
  ```

L'étalonnage peut désormais commencer avec le package `hand_eye_calibration`:
1. Securely mount the camera on the robot’s gripper.
2. Imprimez un AprilTag dont l'ID correspond au numéro de tag indiqué dans le fichier `launch` mentionné précédemment, et dont la taille est correctement configurée dans `apriltag_detector/config/tag_parameters` (taille minimale recommandée : 50 mm × 50 mm)
3. Fixez le repère sur une surface fixe située dans le champ de vision de la caméra.
4. Lancez le contrôleur de votre robot et le nœud `apriltag_detector` :

    *Terminal #1:*
    ```bash
    ros2 launch <your_controller_package> <your_launch>
    ```

    Verify that the robot publishes the transformation between its base and its gripper in TF.

    *Terminal #2:*
    ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
    ```

    Vérifiez que le détecteur AprilTag diffuse la transformation entre la caméra et le marqueur.

    *Pour afficher les informations de la caméra,*

    *Terminal #3:*
    ```bash
    ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
    ```
    *Modifiez `image:=/` en fonction du nœud que vous avez utilisé pour publier `image_raw`.*

5. Lancez le package "hand_eye_calibration":

    *Terminal #4:*
      ```bash
      ros2 launch hand_eye_calibration calibration_<robot_name>_<camera_name>.launch.py
      ```
    Vous trouverez ci-dessous quelques exemples de fichiers de lancement, en fonction du robot et de la caméra que vous utilisez :
    * `calibration_explorer_camera_usb.launch.py`
    * `calibration_kinova_camera_kinova.launch.py`
    
6. Recueillir les mesures nécessaires à la réalisation de la calibration :

    *Terminal #5:*
      ```bash
      ros2 service call /hand_eye_calibration/capture_point std_srvs/srv/Trigger {}
      ```

    Repositionnez ensuite le robot tout en maintenant le marqueur dans le champ de vision de la caméra afin d'effectuer un nouvel enregistrement.
    Conseils :
    a. Le robot doit être parfaitement immobile lors de la prise de mesure.
    b. Essayez d'effectuer des mesures variées, dans lesquelles la position et l'orientation du robot changent de manière significative.
    c. Effectuez les mesures en plaçant la caméra assez loin et proche du tag.
    d. Enregistrez au moins 3 échantillons pour effectuer l'estimation. Il est recommandé d'en réaliser 15.

7. Récupérez les valeurs de la transformation estimée dans le terminal :
`[hand_eye_calibration]: transform: tx, ty, tz, qx, qy, qz, qw: [-0.0321, 0.0260, 0.0786, 0.6105, -0.5911, 0.3772, -0.3683]`

    Enregistrez ces valeurs dans un fichier « .yaml » dédié au couple robot/caméra, dans le dossier de configuration "visual_servoing" :
    `~/workspace_ws/src/input_interfaces/visual_servoing/config/handeye_tf_<robot_type>_<camera_type>.yaml`

    Contenu du fichier de configuration :
    ```yaml
    %YAML:1.0
    ee_frame: tool0         // “tool0” for Explorer, or “end_effector_link” for Kinova Gen3
    camera_frame: camera_link
    tx: -0.0321
    ty: 0.000
    tz: 0.0786
    qx: 0.6105
    qy: -0.5911
    qz: 0.3772
    ```
    Veillez à saisir les mêmes valeurs pour `robot_type` et `camera_type` que celles précédemment spécifiées dans le fichier de configuration `visual_servoing`, afin qu'elles soient correctement prises en compte.


### c/ Configuration des apriltags utilisées (à effectuer pour chaque nouvelle tâche)
Il existe différents types d'Apriltag en fonction de la surface sur laquelle il sera fixé (surface plane, surface cylindrique).

| Famille | Caractéristique |
| :---: | :---: |
| tag36h11 | Une famille classique, largement utilisée en robotique |
| tagStandard41h12 | Nouvelle structure présentant une densité d'informations plus élevée |
| tagStandard52h13 | Grande capacité d'identification |
| tagCircle21h7 | Marqueurs circulaires |
| tagCircle49h12 | Des marqueurs circulaires plus complexes |

*En effet, la famille "tag36h11" est la plus couramment utilisée en robotique, tandis que la famille "tagStandard41h12" est celle que les développeurs recommandent pour les nouveaux projets.*

Pour l'instant, `apriltag_detector` ne prend en charge que la famille `tag36h11`.

Vous trouverez quelques exemples dans le fichier `/input_interfaces/visual_servoing/doc/tag_examples.pdf`.
Et vous en trouverez d'autres ici : https://github.com/AprilRobotics/apriltag-imgs.git

L'efficacité du suivi dépend de la position et de la taille de l'Apriltag dans l'image renvoyée par la caméra :
* plus l'Apriltag est grand et centré dans l'image,
* plus la détection sera efficace.

Voici deux exemples : l'un avec un petit tag mal placée dans le champ de vision de la caméra, et l'autre avec un tag bien placée, de grande taille et centrée dans le champ de vision de la caméra.

<img src="doc/incorrect_placement_of_the_tag_within_the_image.png" alt="incorrect_placement_of_the_tag_within_the_image" width="600"/>
<img src="doc/incorrect_placement_of_the_tag_within_the_image_external_view.png" alt="incorrect_placement_of_the_tag_within_the_image_external_view" width="600"/>
<div align="center">

*figure : placement incorrect du tag*

</div>
<img src="doc/correct_placement_of_the_tag_within_the_image.png" alt="correct_placement_of_the_tag_within_the_image" width="600"/>
<img src="doc/correct_placement_of_the_tag_within_the_image_external_view.png" alt="correct_placement_of_the_tag_within_the_image_external_view" width="600"/>
<div align="center">

  *figure : tag correctement placé*
</div>

*Rappel :*
Vous pouvez afficher le flux de la caméra à l'aide de "image_view".
* Si vous utilisez l'option `video_flow_by = "usb_cam"`, lancez le flux vidéo de votre nœud, puis ajoutez la ligne suivante :
  ```bash
  ros2 run image_view image_view image:=/color/image_rawe
  ```
* Si vous utilisez l'option `video_flow_by = "open_cv"`, lancez :

  ```bash
  ros2 launch apriltag_detector apriltag_detector.launch.py
  ```
  
  ```bash
  ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
  ```

Pour déterminer la taille et l'emplacement de l'Apriltag adapté à votre cas de figure, placez la pince du robot en position de préhension/d'interaction avec l'objet à étiqueter.


À partir des Apriltags dont vous disposez, choisissez :
* un emplacement où la caméra peut le voir
* une taille du tag qui occupe une grande partie du champ de vision de la caméra
* avec un identifiant différent de ceux utilisés dans d’autres scénarios que vous avez pu mettre en place par le passé

Une fois la sélection effectuée, fixez le tag à l’emplacement désigné.
Notez l'identifiant du tag.

Vous pouvez désormais spécifier la taille du tag utilisée dans le fichier de configuration :

`~/workspace_ws/src/tools/apriltag_detector/config/tags_params.yaml`

Par exemple, pour un tag dont l'identifiant est "1" et dont la taille est de "0,020" mètre :
```yaml
apriltag_detector:
  ros__parameters:
    tag_sizes:
      “1”: 0.020
```

### d/ Enregistrement des positions et exécution (à effectuer pour chaque nouvelle tâche)

Une fois que vous avez sélectionné et configuré l'apriltag que vous souhaitez utiliser pour votre scénario, vous pouvez suivre la procédure pour enseigner au robot la ou les positions vers lesquelles il doit se déplacer, en fonction de la position de l'objet avec lequel il va interagir.

Par exemple, nous allons ici mettre en place un scénario pour saisir un porte-outil.

Nous sommes prêts à commencer l'enregistrement.
La séquence sera enregistrée à l'envers, ce qui signifie que nous commencerons par la position finale et nous nous éloignerons progressivement de l'objet jusqu'à atteindre la position de départ du robot avant qu'il n'interagisse avec l'objet.


1. Commencez par lancer `visual_servoing`, `apriltag_detector` et votre nœud ROS pour les données de flux de la caméra, si vous en utilisez un :
    ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
    ros2 launch visual_servoing visual_servoing.launch.py
    ```

    * *option 1 pour `kinova_vision`:*
      ```bash
      ros2 launch kinova_vision kinova_vision.launch.py
      ```
    
    * *option 2 pour `usb_cam` :*
      ```bash
      ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
      ```

    Et pour voir le retour caméra :
      ```bash
      ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
      ```

    Remplacez le contenu de `image:=/` par le topic que vous utilisez pour publier votre flux caméra.

2. Positionnez la pince du robot de manière à ce qu'elle soit prête à interagir avec l'objet en question. Ici, nous saisissons le porte-outil.

   Si l'étape précédente a été effectuée correctement, le tag devrait être visible dans le champ de vision de la caméra et en gros plan.

    <img src="doc/recording_positions_interface_&_camera_view_1.png" alt="recording_positions_interface_&_camera_view_1" width="600"/>
    <img src="doc/recording_positions_1.png" alt="recording_positions_1" width="600"/>

   Pour vous assurer qu'aucune position antérieure n'a été enregistrée avec cet identifiant de balise, cliquez une fois sur le bouton "visual_servoing: clear".

    <img src="doc/clear_button.png" alt="clear_button" width="600"/>

3. Sur l'interface Web ou depuis votre appareil, enregistrez l'image capturée par la caméra à l'aide du bouton "visual_servoing : save".

    <img src="doc/save_button.png" alt="save_button" width="600"/>

4. Éloignez légèrement la pince du porte-outil ou de l'objet, assurez-vous que le tag soit entièrement visible sur l'image, puis enregistrez cette nouvelle image à l'aide du bouton "visual_servoing : save".

    <img src="doc/recording_positions_interface_&_camera_view_2.png" alt="recording_positions_interface_&_camera_view_2" width="600"/>
    <img src="doc/recording_positions_2.png" alt="recording_positions_2" width="600"/>

5. Si nécessaire, éloignez une deuxième fois la pince du porte-outil ou de l'objet afin de créer une nouvelle position intermédiaire.

    <img src="doc/recording_positions_interface_&_camera_view_3.png" alt="recording_positions_interface_&_camera_view_3" width="600"/>
    <img src="doc/recording_positions_3.png" alt="recording_positions_3" width="600"/>

6. Et voilà ! vous venez d'apprendre l'intégralité de la séquence d'approche permettant au robot de saisir le porte-outil ou l'objet équipé de l'Apriltag. Pour vérifier, exécutez la séquence avec le bouton "visual_servoing : On" (true). Le robot exécutera la séquence apprise et restera en mode asservi sur la dernière position de la liste.

    <img src="doc/animation.gif" alt="animation.gif" width="600"/>

7. Une fois la position finale atteinte et/ou si vous souhaitez désactiver le mode servo, cliquez à nouveau sur "visual_servoing : On" (false).

## Résumé
### Configuration :
Pour configurer les paramètres, vous devez renseigner les paramètres suivants :

`src/visual_servoing/config/visual_servoing.yaml` :
```yaml
visual_servoing:
  ros__parameters:
    camera_type: “<to_complet>”           // “camera_usb” ou “camera_kinova” ou “camera_oak”
    robot_type: “<to_complet>”            // “kinova” ou “explorer”
```

`src/tools/apriltag_detector/config/tags_params.yaml` :
```yaml
apriltag_detector:
  ros__parameters:
    camera_id: <to_complet>               // Utilisez la commande « ls /dev/video* » pour identifier la source du flux vidéo
    video_flow_by: <to_complet>           // “open_cv” ou “usb_cam” ou “kinova_vision”
    tag_sizes:
      “<your_tag_id>”: <size_of_tag_id>   // Indiquez les numéros des tag utilisées et leur longueur en mètres
```

`src/visual_servoing/config/handeye_tf_<robot_type>_<camera_type>.yaml` :
```yaml
%YAML:1.0
---
ee_frame: <to_complet>                    // “tool0” pour Explorer, ou “end_effector_link” pour Kinova Gen3
camera_frame: camera_link

tx: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"
ty: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"
tz: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"

qx: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"
qy: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"
qz: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"
qw: <to_complet>                          // à compléter en fonction de l'estimation "hand_eye_calibration"
```
### Guide de démarrage rapide :
  ```bash
    ros2 launch apriltag_detector apriltag_detector.launch.py
    ros2 launch visual_servoing visual_servoing.launch.py
  ```

  * *option 1 pour `kinova_vision`:*
    ```bash
      ros2 launch kinova_vision kinova_vision.launch.py
    ```
    
  * *option 2 pour `usb_cam` :*
    ```bash
      ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0
    ```
  
Et pour voir le flux de la caméra :
  ```bash
    ros2 run image_view image_view image:=/apriltag_detector/color/image_raw
  ```
  Remplacez le contenu de `image:=/` par le topic que vous utilisez pour publier votre flux caméra.

Vous pouvez également créer votre propre package consacré à la publication des topics suivants :
  * "visual_servoing: clear" => `/ui/visual_servoing/clear` `Type: std_msgs/msg/String`
  * "visual_servoing: On" => `/ui/visual_servoing/on` `Type: std_msgs/msg/Bool` (`true`=ON et `false`=OFF)
  * "visual_servoing: save" => `/ui/visual_servoing/save`  `Type: std_msgs/msg/String`


Le topic de sortie du package qui renvoie les vitesses de la pince du robot dans le repère de la base du robot :

  * Name: `/visual_servoing_cartesian_command`
  * Type: `geometry_msgs/msg/TwistStamped`
