FROM python:3.12.16-slim-trixie@sha256:5b5fe805d367f8f5a359ded6ab2652b7f9a206453ee6ee789c0045ba6ec15016
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py notify.py frontdesk_notify/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0
EXPOSE 15796
CMD ["python3", "-m", "frontdesk_notify.main"]
