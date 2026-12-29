"""Exact native gRPC wire definitions from installed Y1 firmware 0.10.

No reflection or SDK downloads at runtime; methods are explicitly selected by
adapters. Timeouts never replay commands. Source notes: protocol/README.md.
"""
from __future__ import annotations
import base64
import json
from pathlib import Path
import threading


class DriveAborted(RuntimeError):
    """A servo frame lost its lease or was cancelled before transmission."""


class FirmwareError(RuntimeError):
    """The native firmware answered with an error field.

    This is a refusal the firmware is sure about, as opposed to a transport
    failure where the request may still have arrived. Callers that gate motion
    must be able to tell the two apart, so the distinction is carried by the
    type and never by the message text. Subclasses ``RuntimeError`` so existing
    handlers keep working.
    """


def rpc_options(budget):
    """Recompute a shared deadline before each call, including discovery."""
    return {} if budget is None else {'timeout':budget(), 'budget':budget}


class FirmwareRpc:
    def __init__(self, endpoints=None):
        import grpc
        from google.protobuf import descriptor_pb2, descriptor_pool, message_factory, json_format
        self.grpc, self.factory, self.json = grpc, message_factory, json_format
        self.pool = descriptor_pool.DescriptorPool()
        files = {n: descriptor_pb2.FileDescriptorProto.FromString(base64.b64decode(v))
                 for n, v in json.loads(Path(__file__).with_name('protocol').joinpath('firmware-0.10.json').read_text()).items()}
        while files:
            before = len(files)
            for n, descriptor in list(files.items()):
                try:
                    self.pool.Add(descriptor)
                except Exception:
                    continue
                del files[n]
            if len(files) == before:
                raise RuntimeError('firmware_schema_dependencies_missing: ' + ','.join(files))
        self.endpoints = endpoints or {'navigation': '192.168.1.4:3000',
                                       'motion': '192.168.1.112:3000', 'interaction': '192.168.1.111:3000',
                                       'registry': '192.168.1.4:50060',
                                       'slam':'192.168.1.4:3005','navigator':'192.168.1.4:3004'}
        self.lock = threading.RLock()
        self.closed = False
        self.channels = {k: grpc.insecure_channel(v, options=[('grpc.max_receive_message_length', 16*1024*1024)])
                         for k, v in self.endpoints.items()}

    def discover(self, service, *, budget=None):
        # An explicit empty key is the firmware's read-only list-all query.
        result = self.call('registry', 'rosa.service.grpc.ServiceResolver', 'ResolveServices',
                           {'key': {}}, **rpc_options(budget))
        endpoints = [endpoint['grpc'] for entry in result.get('ok', {}).get('value', [])
                     for endpoint in entry.get('endpoints', [])
                     if endpoint.get('grpc', {}).get('service_fqn') == service]
        if len(endpoints) != 1:
            raise RuntimeError('native_service_missing_or_ambiguous: '+service)
        endpoint = endpoints[0]
        # This robot's providers must stay on its LAN, never follow arbitrary registry hosts.
        if endpoint['host'] not in ('192.168.1.4', '192.168.1.112', '192.168.1.111'):
            raise RuntimeError('native_service_outside_robot_subnet')
        key = endpoint['host']+':'+str(endpoint['port'])
        with self.lock:
            if self.closed:
                raise RuntimeError('firmware_rpc_closed')
            if key not in self.channels:
                self.channels[key] = self.grpc.insecure_channel(key, options=[('grpc.max_receive_message_length', 16*1024*1024)])
        return key

    def call(self, board, service, method, args=None, timeout=3, *, budget=None):
        descriptor = self.pool.FindServiceByName(service).methods_by_name[method]
        request = self.factory.GetMessageClass(descriptor.input_type)()
        self.json.ParseDict(args or {}, request)
        response = self.factory.GetMessageClass(descriptor.output_type)
        channel = self.channels[self.discover(service,budget=budget)] if board == 'discovered' else self.channels[board]
        factory = channel.unary_stream if descriptor.server_streaming else channel.unary_unary
        invoke = factory('/'+service+'/'+method, request_serializer=lambda x: x.SerializeToString(),
                         response_deserializer=response.FromString)
        if budget is not None:
            # Channel lookup and service discovery also spend the same lease.
            timeout = min(timeout,budget())
            if method == 'Drive':
                request.watchdog_timeout = min(request.watchdog_timeout,int(timeout*1000)*1_000_000)
                # The final RPC timeout may be shorter than the shared lease.
                # Never round up a short lease or send a subminimum watchdog.
                if request.watchdog_timeout < 20_000_000:
                    raise DriveAborted('expired')
        value = invoke(request, timeout=timeout)
        if descriptor.server_streaming:
            stream = value
            try:
                value = next(stream)
            finally:
                stream.cancel()
        for field in value.DESCRIPTOR.fields:
            if field.message_type and (field.name == 'error' or field.name.endswith('_error')) and value.HasField(field.name):
                raise FirmwareError('firmware_error: ' + str(getattr(value,field.name))[:400])
        # Image bytes must not traverse protobuf JSON/base64 and then HTTP JSON.
        # Keep all other methods on the original dictionary contract.
        data = None
        if service == 'rosa.hardware.grpc.CameraService' and method == 'CaptureFrame' and value.HasField('ok'):
            data = bytes(value.ok.data)
            value.ok.ClearField('data')
        result = self.json.MessageToDict(value, preserving_proto_field_name=True,
                                         always_print_fields_with_no_presence=True)
        if data is not None:
            result['ok']['data'] = data
        return result

    def close(self):
        with self.lock:
            self.closed = True
            channels = list(self.channels.values())
        for channel in channels:
            channel.close()
