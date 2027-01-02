# Ubuntu 24.04. The ROS lock and Pixi binary currently target linux/amd64.
FROM ubuntu:24.04@sha256:541f4bc68ba6724c7bbf055e3f8e9fd1be134f690a5521a22e7904249ed82f09 AS common
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ca-certificates=20261130ubuntu0.24.04.1 \
    curl=8.5.0-2ubuntu10.18 \
    python3-venv=3.12.3-0ubuntu2.1 \
    libosmesa6=25.1.7-1ubuntu2~24.04.2 \
    libgl1=1.7.0-1build1 \
    libglfw3=3.3.10-1build1 \
    libglib2.0-0t64=2.80.0-6ubuntu3.10 \
    && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL https://github.com/prefix-dev/pixi/releases/download/v0.87.0/pixi-x86_64-unknown-linux-musl.tar.gz -o /tmp/pixi.tar.gz \
    && echo "8b101f60fcd7a3792e5788f92477f9e5d77ab7aa57f30ab25e244fbf7bac6aa7  /tmp/pixi.tar.gz" | sha256sum -c - \
    && tar -xzf /tmp/pixi.tar.gz -C /usr/local/bin pixi && rm /tmp/pixi.tar.gz

WORKDIR /opt/mrp/ros2
COPY ros2/pixi.toml ros2/pixi.lock ./
RUN pixi install --locked && rm -rf /root/.cache/rattler
COPY ros2/src/ src/
COPY ros2/simulation.launch.py .
COPY tests/ros2/run-smoke.sh /opt/mrp/tests/ros2/
COPY tests/ros2/mrp_smoke/ /opt/mrp/tests/ros2/mrp_smoke/
COPY ros2/description/ description/
RUN pixi run --locked build
COPY config/development-tools/clang-format /opt/mrp/.clang-format
COPY config/development-tools/clang-tidy.yaml /opt/mrp/config/development-tools/clang-tidy.yaml
COPY tests/quality/clang-tidy.sh /opt/mrp/tests/quality/clang-tidy.sh
RUN python3 -m venv /tmp/mrp-tidy \
    && /tmp/mrp-tidy/bin/pip install --no-cache-dir clang-tidy==23.1.7 \
    && PATH="/tmp/mrp-tidy/bin:${PATH}" bash /opt/mrp/tests/quality/clang-tidy.sh build/mrp_control src/mrp_control/system.cpp \
    && PATH="/tmp/mrp-tidy/bin:${PATH}" bash /opt/mrp/tests/quality/clang-tidy.sh build/mrp_smoke ../tests/ros2/mrp_smoke/reply.cpp \
    && rm -rf /tmp/mrp-tidy
WORKDIR /opt/mrp
COPY requirements.txt .
RUN python3 -m venv /opt/simulation && /opt/simulation/bin/pip install --no-cache-dir -r requirements.txt \
    && /opt/simulation/bin/pip check
COPY external/mujoco_menagerie/franka_emika_panda/ external/mujoco_menagerie/franka_emika_panda/
COPY shared/ shared/
COPY config/ config/
ENV MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 PYTHONDONTWRITEBYTECODE=1
RUN install -d -o ubuntu -g ubuntu /output
WORKDIR /output
USER ubuntu

FROM common AS moveit
USER root
WORKDIR /opt/mrp/workspaces/moveit
COPY workspaces/moveit/pixi.toml workspaces/moveit/pixi.lock ./
RUN pixi install --locked && rm -rf /root/.cache/rattler
COPY workspaces/moveit/CMakeLists.txt ./
COPY tests/ros2/check_planner.cpp /opt/mrp/tests/ros2/
COPY workspaces/moveit/src/ src/
RUN pixi run --locked build
RUN python3 -m venv /tmp/mrp-tidy \
    && /tmp/mrp-tidy/bin/pip install --no-cache-dir clang-tidy==23.1.7 \
    && PATH="/tmp/mrp-tidy/bin:${PATH}" bash /opt/mrp/tests/quality/clang-tidy.sh build src/planner.cpp src/planning_scene.cpp ../../tests/ros2/check_planner.cpp \
    && rm -rf /tmp/mrp-tidy
USER ubuntu
COPY workspaces/moveit/preview.py /opt/mrp/preview.py
COPY workspaces/moveit/config/ config/
COPY workspaces/moveit/launch/*.py launch/
COPY workspaces/moveit/plan.sh ./
CMD ["bash", "plan.sh"]

FROM common AS mathematical
COPY workspaces/mathematical/ /opt/mrp/workspaces/mathematical/
COPY main.py /opt/mrp/
ENV PATH="/opt/simulation/bin:${PATH}"
CMD ["python", "/opt/mrp/main.py", "--snapshot"]
