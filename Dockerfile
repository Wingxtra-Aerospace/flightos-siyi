# syntax=docker/dockerfile:1
FROM debian:bookworm-slim
RUN apt-get update     && apt-get install -y --no-install-recommends python3 python3-pip python3-gi gir1.2-gst-rtsp-server-1.0        gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad     && pip3 install --no-cache-dir --break-system-packages pymavlink==2.4.50     && rm -rf /var/lib/apt/lists/*
COPY app/ /opt/flightos-siyi/
ENV SIYI_DATA_DIR=/data SIYI_WEB_PORT=8074 PYTHONUNBUFFERED=1

ARG VERSION=0.0.0
ENV SIYI_EXTENSION_VERSION=${VERSION}
LABEL version="${VERSION}" \
      type="device-integration" \
      tags='["camera","gimbal","siyi"]' \
      authors='[{"name":"Wingxtra Aerospace Ltd.","email":"hello@wingxtra.com"}]' \
      company='{"name":"Wingxtra Aerospace Ltd.","about":"SIYI gimbal control for FlightOS","email":"hello@wingxtra.com"}' \
      readme="https://raw.githubusercontent.com/Wingxtra-Aerospace/flightos-siyi/main/README.md" \
      links='{"github":"https://github.com/Wingxtra-Aerospace/flightos-siyi"}' \
      org.opencontainers.image.title="SIYI Gimbal" \
      org.opencontainers.image.description="Controls SIYI gimbal cameras over Ethernet from FlightOS, ArduPilot and Cockpit" \
      org.opencontainers.image.source="https://github.com/Wingxtra-Aerospace/flightos-siyi" \
      permissions='{"ExposedPorts":{"8074/tcp":{}},"HostConfig":{"NetworkMode":"host","Binds":["/usr/blueos/extensions/siyi:/data"],"RestartPolicy":{"Name":"unless-stopped"}}}'
EXPOSE 8074
HEALTHCHECK --interval=15s --timeout=3s --start-period=10s --retries=3 \
    CMD python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8074/health', timeout=2)" || exit 1
CMD ["python3", "/opt/flightos-siyi/main.py"]
