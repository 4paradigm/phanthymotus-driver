FROM python:3.12-slim
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py notify.py frontdesk_notify/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
EXPOSE 15796
CMD ["python3", "-m", "frontdesk_notify.main"]
