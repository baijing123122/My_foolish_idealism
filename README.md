# My_foolish_idealism

机器人代码总入口。轮腿和四轮车分别在独立仓库中维护，本仓库通过 Git 子模块记录它们的版本。

| 项目 | 仓库 | 内容 |
| --- | --- | --- |
| 轮腿 | [Leg](https://github.com/baijing123122/Leg) | 2027_Soldier_Leg 的 Chassis、Gimbal 工程 |
| 四轮车 | [Four_Wheel](https://github.com/baijing123122/Four_Wheel) | 2026Soldier_MC_v2(RMUC)1.1、26Soldier_omg -PowerControl 6.4、小破老代码三个版本 |

点击目录中的 `Leg` 或 `Four_Wheel` 即可进入对应仓库。

## 下载所有项目

```bash
git clone --recurse-submodules https://github.com/baijing123122/My_foolish_idealism.git
```

如果已经克隆过总入口：

```bash
git pull
git submodule update --init --recursive
```

## 更新代码

在对应子仓库内提交、推送代码后，再回到总入口提交子模块版本的变化：

```bash
git add Leg Four_Wheel
git commit -m "Update robot project versions"
git push
```

轮腿代码原先位于本仓库的 `2027_Soldier_Leg/`，现已拆分到 `Leg` 仓库，原来的提交仍保留在历史中。各工程的编译入口和导入说明见子仓库 README。
