FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    gcc-mingw-w64-x86-64 \
    gcc-arm-none-eabi \
    libnewlib-arm-none-eabi \
    binutils-arm-none-eabi \
    git \
    ca-certificates \
    curl \
    python3 \
    ruby \
    xz-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /work
