# SpaceMouse 遥操作按键说明 / Téléopération SpaceMouse : fonctions des touches

适用脚本 / Script concerné : `spacemouse.py`
设备 / Périphérique : 3Dconnexion Universal Receiver (USB `256f:c652`), pyspacemouse 1.1.4

> **中文**：按键对应关系来自代码和 pyspacemouse 的按键表（SpaceMouse Pro Wireless 布局），尚未在实机上逐键验证。
>
> **Français** : la correspondance des touches provient du code et de la table de pyspacemouse (disposition SpaceMouse Pro Wireless) ; elle n'a pas encore été vérifiée touche par touche sur le matériel.

---

## 1. 启动 / Lancement

```bash
python3 spacemouse.py <robot-hostname>
```

**中文**：启动后机械臂会先自动运动到初始位姿，然后才进入遥操作。启动前请确认工作空间内无人无障碍物。

**Français** : au démarrage, le bras se déplace d'abord automatiquement vers sa pose initiale, puis la téléopération commence. Vérifiez avant de lancer que l'espace de travail est dégagé.

---

## 2. 按键 / Touches

| 实体按键 / Touche | 代码 / Code | 功能 (中文) | Fonction (français) |
|---|---|---|---|
| **1** | `buttons[5]` | 机械臂回到初始位姿，然后恢复遥操作 | Retour du bras à la pose initiale, puis reprise de la téléopération |
| **3** | `buttons[7]` | 夹爪闭合抓取（力 60 N，速度 0.08 m/s） | Fermeture de la pince pour saisir (force 60 N, vitesse 0,08 m/s) |
| **4** | `buttons[8]` | 夹爪完全张开（宽度 0.08 m，速度 0.12 m/s） | Ouverture complète de la pince (largeur 0,08 m, vitesse 0,12 m/s) |
| 其他键 / Autres touches | — | 无功能 | Aucune fonction |

**中文**
- 代码里的下标从 0 开始，所以 `buttons[7]` 是标着「3」的键，不是「7」。
- 夹爪只有"全闭抓取"和"全开"两个动作，不能连续调节开合宽度。
- 请短按后松开。按住不放会在动作完成后重复触发。
- 夹爪动作和回初始位姿都需要一点时间才能完成，期间不要连续按键。

**Français**
- Les indices du code commencent à 0 : `buttons[7]` est donc la touche marquée « 3 », pas « 7 ».
- La pince n'a que deux actions, « fermer pour saisir » et « ouvrir complètement » ; l'ouverture ne se règle pas en continu.
- Appuyez brièvement puis relâchez. Une touche maintenue redéclenche l'action dès qu'elle est terminée.
- Les mouvements de la pince et le retour à la pose initiale prennent un peu de temps ; n'enchaînez pas les appuis pendant ce temps.

---

## 3. 控制帽（六自由度）/ Capuchon de commande (6 degrés de liberté)

**中文**：控制帽控制末端在机器人基坐标系下的速度。推得越多，速度越快；松手回中即停止。

**Français** : le capuchon commande la vitesse de l'effecteur dans le repère de base du robot. Plus on pousse, plus la vitesse est élevée ; relâcher le capuchon arrête le mouvement.

| SpaceMouse 轴 / Axe | 机器人运动 (中文) | Mouvement du robot (français) | 最大速度 / Vitesse max. |
|---|---|---|---|
| `y` | 沿基座 X 轴平移 | Translation selon l'axe X de la base | 0.10 m/s |
| `x` | 沿基座 Y 轴平移（方向取反） | Translation selon l'axe Y de la base (sens inversé) | 0.10 m/s |
| `z` | 沿基座 Z 轴平移（上下） | Translation selon l'axe Z de la base (haut/bas) | 0.10 m/s |
| `roll` | 绕基座 X 轴旋转 | Rotation autour de l'axe X de la base | 0.3 rad/s |
| `pitch` | 绕基座 Y 轴旋转 | Rotation autour de l'axe Y de la base | 0.3 rad/s |
| `yaw` | 绕基座 Z 轴旋转（方向取反） | Rotation autour de l'axe Z de la base (sens inversé) | 0.5 rad/s |

---

## 4. 退出 / Arrêt

**中文**：在终端按 `Ctrl+C` 结束程序。紧急情况请直接按机器人的急停按钮。

**Français** : appuyez sur `Ctrl+C` dans le terminal pour arrêter le programme. En cas d'urgence, utilisez directement le bouton d'arrêt d'urgence du robot.
