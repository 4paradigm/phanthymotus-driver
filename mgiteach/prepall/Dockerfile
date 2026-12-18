FROM python:3.12-slim
WORKDIR /work
COPY requirements.txt ./
RUN pip install --no-cache-dir -r requirements.txt
COPY common/ ./common/
COPY main.py device.py config.yaml ./
COPY deploy/ /deploy/
ENV PYTHONUNBUFFERED=1
EXPOSE 15752
CMD ["python", "/work/main.py"]
