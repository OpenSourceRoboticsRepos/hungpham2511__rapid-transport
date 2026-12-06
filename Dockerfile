# rapid-transport (ICRA 2019, "Critically fast pick-and-place with suction cups")
# headless replication image
#
# Ubuntu 16.04 (ros:kinetic-ros-base-xenial base; ROS itself is not used)
# + OpenRAVE 0.9 (commit 7c5f5e27, as in crigroup/openrave-installation)
# + FCL 0.5.0 + toppra 0cb963e (2019-02; the README's 86cd270 is too old for the code) + the
# hungpham2511/qpOASES fork with its Python bindings + cvxpy 0.4 + pycddlib.
# Python 2.7 only (the code uses print statements / raw_input). CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/hungpham2511__rapid-transport:demo .
# Run (unit tests + contact-constraint generation + pick-and-place demo on
# the paper's exp2 scenario + kinematic-only vs contact-constrained retiming):
#   docker run --rm --name osrr_rapidtransport osrr/hungpham2511__rapid-transport:demo
# Options (env): DEMO_SCENE=scenarios/exp1.scenario.yaml (default exp2),
#   DEMO_SKIP_TESTS=1 to skip pytest.
FROM ros:kinetic-ros-base-xenial

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# The ROS apt key shipped in the image expired; refresh it.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
 && apt-key del 421C365BD9FF1F717815A3895523BAEEB01FA116 >/dev/null 2>&1 || true
RUN apt-get update -o Acquire::AllowInsecureRepositories=true || true \
 && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
 && echo "deb http://packages.ros.org/ros/ubuntu xenial main" > /etc/apt/sources.list.d/ros1.list \
 && apt-get update

# OpenRAVE dependencies (from crigroup/openrave-installation, 16.04 branch)
RUN apt-get install -y --no-install-recommends build-essential cmake g++ git \
      python-dev python-setuptools wget ipython python-h5py python-numpy \
      python-pip python-wheel python-scipy qt5-default minizip \
      ann-tools libann-dev libassimp-dev libavcodec-dev libavformat-dev \
      libeigen3-dev libfaac-dev libflann-dev libfreetype6-dev liblapack-dev \
      libglew-dev libgsm1-dev libmpfi-dev libmpfr-dev libode-dev libogg-dev \
      libpcre3-dev libqhull-dev libswscale-dev libtinyxml-dev libvorbis-dev \
      libx264-dev libxml2-dev libxvidcore-dev libbz2-dev \
      libsoqt-dev-common libsoqt4-dev libccd-dev libcollada-dom2.4-dp-dev \
      liblog4cxx-dev libminizip-dev octomap-tools \
      libboost-all-dev libboost-python-dev \
 && rm -rf /var/lib/apt/lists/*

# sympy 0.7.1 is required by the IKFast generator of OpenRAVE 0.9
RUN pip install --no-cache-dir sympy==0.7.1

# FCL 0.5.0
RUN git clone https://github.com/flexible-collision-library/fcl /opt/fcl \
 && cd /opt/fcl && git checkout 0.5.0 && mkdir build && cd build \
 && cmake .. -DFCL_BUILD_TESTS=OFF -DCMAKE_BUILD_TYPE=Release \
 && make -j"$(nproc)" && make install && cd / && rm -rf /opt/fcl

# OpenRAVE 0.9 (same commit as openrave-installation for 14.04/16.04)
RUN git clone https://github.com/rdiankov/openrave.git /opt/openrave \
 && cd /opt/openrave && git checkout 7c5f5e27eec2b2ef10aa63fbc519a998c276f908 \
 && mkdir build && cd build \
 && cmake -DODE_USE_MULTITHREAD=ON -DCMAKE_BUILD_TYPE=Release \
          -DOPT_VIDEORECORDING=OFF -DOPT_MATLAB=OFF -DOPT_OCTAVE=OFF .. \
 && make -j"$(nproc)" && make install && cd / && rm -rf /opt/openrave

# --- rapid-transport specific part ------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
      libgmp-dev python-tk python-yaml \
 && rm -rf /var/lib/apt/lists/*

# Modern pip for Python 2.7 (honours python_requires), then py2-compatible pins
RUN curl -sSL https://bootstrap.pypa.io/pip/2.7/get-pip.py -o /tmp/get-pip.py \
 && python /tmp/get-pip.py "pip==20.3.4" "setuptools==44.1.1" "wheel==0.37.1" \
 && rm /tmp/get-pip.py
RUN pip install --no-cache-dir --ignore-installed "numpy==1.16.6" "scipy==1.2.3" "cython==0.29.36" \
      "matplotlib==2.2.5" "coloredlogs==14.0" "pyyaml==5.4.1" "pycddlib==2.1.0" \
      "pytest==4.6.11" "enum34" "ecos==2.0.7.post1" "scs==2.1.1-2" \
      "multiprocess==0.70.12.2" "fastcache==1.1.0" "toolz==0.10.0" "CVXcanon==0.1.1" \
 && pip install --no-cache-dir --no-deps "cvxpy==0.4.11"

# qpOASES (the fork used by toppra's CI) with its Cython Python interface
RUN git clone https://github.com/hungpham2511/qpOASES /opt/qpOASES \
 && cd /opt/qpOASES && mkdir -p bin && make -j3 \
 && cd interfaces/python && python setup.py install

# toppra: the README pins 86cd270 (2018-08) but the repo code (2019-03) calls
# compute_constraint_params(path, gridpoints, scaling), added in toppra 29c008f
# (2018-10). Use the last toppra develop commit before the repo's HEAD date.
RUN git clone https://github.com/hungpham2511/toppra /opt/toppra \
 && cd /opt/toppra && git checkout 0cb963e \
 && pip install --no-cache-dir --no-deps --no-build-isolation .

# Pre-generate the IKFast Transform6D solvers of the suction-cup manipulators
# (cached in ~/.openrave so the demo does not compile them at run time)
ENV MPLBACKEND=Agg
COPY models /opt/rapid-transport/models
COPY docker/prepare_ikfast.py /opt/rapid-transport/docker/prepare_ikfast.py
RUN python /opt/rapid-transport/docker/prepare_ikfast.py

COPY . /opt/rapid-transport
WORKDIR /opt/rapid-transport
RUN pip install --no-cache-dir --no-deps -e .

CMD ["/opt/rapid-transport/docker/run_demo.sh"]
