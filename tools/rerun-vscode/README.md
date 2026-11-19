# Rerun Live Panel

在 VS Code 编辑器内打开 Rerun 0.37.1 实时视图，支持本地和 Remote-SSH 工作区。

AI编写，纯VIBE CODING，配置，不会用，出错找AI

## 打开与配置

1. 点击左侧活动栏的波形图标 **Rerun Live**，在「连接与配置」中点击 **打开实时面板**。也可以直接点击编辑器标签栏右上角的 **Rerun Live: Connect** 图标。空间不足时可在右上角的「…」中找到它。
2. 点击 **选择蓝图文件**，选择已有的 `.rbl`。插件记住当前工作区的选择；再次选择即可切换布局。蓝图的应用 ID 应与数据一致。
3. 点击 **配置连接地址** 或侧栏齿轮，在设置页的「工作区」标签修改 **Rerun Live › Endpoint**。地址变更后关闭实时面板，再点按钮打开。

默认地址为 `rerun+http://127.0.0.1:9876/proxy`。使用本机 HTTP 回环地址时，扩展复用已有监听；端口空闲时，使用扩展宿主机上的 Rerun CLI 启动后台服务。关闭面板会停止由该面板启动的服务。Remote-SSH 下，回环地址指向远程工作区主机。可在「输出 → Rerun Live」查看服务日志及读取的蓝图路径。

## 默认蓝图

可以在设置页设置 **Rerun Live › Blueprint**，填写相对工作区目录的路径，例如 `tools/rerun_viewer/nv.rbl`。使用文件选择器保存的蓝图优先。

## 构建与安装

在本目录运行：

```sh
npm ci
npm run package
```

在 VS Code 的扩展视图点击「… → 从 VSIX 安装」，选择本目录生成的 `.vsix`。升级后按 VS Code 提示重新加载窗口。自动启动本地服务需要在扩展宿主机安装 Rerun CLI 0.37.1，并使其位于 PATH 或用户的 Cargo bin 目录。
