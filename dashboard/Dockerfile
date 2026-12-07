FROM python:3.13-slim

RUN useradd --system --uid 10001 --home-dir /data --no-create-home timedash \
    && mkdir -p /data && chown timedash /data
WORKDIR /app
COPY time_dashboard.py index.html ./

USER timedash
ENV DASH_PORT=8080 DASH_DB=/data/time-dashboard.db PYTHONUNBUFFERED=1
EXPOSE 8080
VOLUME ["/data"]
HEALTHCHECK --interval=30s --timeout=5s --start-period=10s \
  CMD python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8080/healthz', timeout=4)" || exit 1
CMD ["python", "/app/time_dashboard.py"]
