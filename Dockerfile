FROM python:3.11-slim

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PORT=8000 \
    WORKCELLFIT_DEMO=1 \
    WORKCELLFIT_MAX_TRIALS=20 \
    WORKCELLFIT_MAX_CONCURRENT_JOBS=1

WORKDIR /app
COPY requirements.txt ./
RUN python -m pip install --no-cache-dir -r requirements.txt
COPY . .
RUN useradd --create-home appuser && chown -R appuser /app
USER appuser
EXPOSE 8000
HEALTHCHECK --interval=30s --timeout=5s --start-period=20s \
  CMD python -c "import os,urllib.request; urllib.request.urlopen('http://127.0.0.1:%s/api/health' % os.environ.get('PORT','8000'), timeout=3)"
CMD ["sh", "-c", "python -m workcellfit.web --host 0.0.0.0 --port ${PORT:-8000}"]
