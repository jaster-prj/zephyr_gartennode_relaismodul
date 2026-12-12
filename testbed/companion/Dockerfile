FROM python:3.13-slim AS relay-model-builder

RUN apt-get update \
    && apt-get install -y --no-install-recommends gcc libc6-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /build
COPY testbed/relay_model/relay_model.c /build/relay_model.c
COPY testbed/relay_model/relay_model.h /build/relay_model.h
RUN gcc -std=c99 -O2 -fPIC -shared relay_model.c -o /librelay_model.so

FROM python:3.13-slim

WORKDIR /app
ENV GARTENNODE_RELAY_MODEL_LIBRARY=/app/librelay_model.so
COPY testbed/companion/requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt
COPY --from=relay-model-builder /librelay_model.so /app/librelay_model.so
COPY testbed/companion/companion.py /app/companion.py
COPY testbed/relay_behavior.py /app/relay_behavior.py
COPY testbed/relay_model/ /app/relay_model/

CMD ["python", "-u", "/app/companion.py"]
