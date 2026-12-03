"""The console as a gRPC service (no ROS).

``load_proto`` compiles proto/console.proto when the gateway starts
(grpc_tools), so the messages are always the ones of the file and of the
installed protobuf. ``Service`` answers the calls with a ``console_core.Console``.
``schema`` describes the messages for the page, which has its own small
protobuf reader (web/pbcodec.mjs).
"""

import atexit
import importlib
import os
import shutil
import sys
import tempfile
import threading
import time
from concurrent import futures

import grpc
from google.protobuf import descriptor as _descriptor
from google.protobuf import descriptor_pb2

SERVICE = "Console"

# What web/pbcodec.mjs reads and writes
_TYPES = {
    _descriptor.FieldDescriptor.TYPE_DOUBLE: "double",
    _descriptor.FieldDescriptor.TYPE_FLOAT: "float",
    _descriptor.FieldDescriptor.TYPE_UINT32: "uint32",
    _descriptor.FieldDescriptor.TYPE_BOOL: "bool",
    _descriptor.FieldDescriptor.TYPE_STRING: "string",
    _descriptor.FieldDescriptor.TYPE_BYTES: "bytes",
    _descriptor.FieldDescriptor.TYPE_ENUM: "enum",
    _descriptor.FieldDescriptor.TYPE_MESSAGE: "message",
}


def load_proto(path):
    """The Python module of the messages in a .proto file."""
    from grpc_tools import protoc

    path = os.path.abspath(path)
    out = tempfile.mkdtemp(prefix="star_nav_console_")
    atexit.register(shutil.rmtree, out, ignore_errors=True)
    status = protoc.main(["protoc", "-I" + os.path.dirname(path), "--python_out=" + out, path])
    if status != 0:
        raise RuntimeError("protoc could not compile %s" % path)
    sys.path.insert(0, out)
    try:
        return importlib.import_module(os.path.basename(path)[:-len(".proto")] + "_pb2")
    finally:
        sys.path.remove(out)


def _methods(pb):
    """name -> (request class, reply class, whether the reply is a stream)"""
    # From the file's own description: older protobuf releases do not say on
    # the method's descriptor whether it streams.
    proto = descriptor_pb2.FileDescriptorProto.FromString(pb.DESCRIPTOR.serialized_pb)
    service = [s for s in proto.service if s.name == SERVICE][0]
    return {m.name: (getattr(pb, m.input_type.split(".")[-1]),
                     getattr(pb, m.output_type.split(".")[-1]), m.server_streaming)
            for m in service.method}


def service_name(pb):
    return pb.DESCRIPTOR.services_by_name[SERVICE].full_name


def schema(pb):
    """The service for the page: methods, messages and enums by their name
    in the package."""
    prefix = pb.DESCRIPTOR.package + "."
    messages, enums = {}, {}

    def name(d):
        return d.full_name[len(prefix):]

    def add_enum(d):
        enums[name(d)] = {str(v.number): v.name for v in d.values}

    def add_message(d):
        fields = []
        for f in d.fields:
            if f.type not in _TYPES:
                raise ValueError("%s.%s: the page's reader (web/pbcodec.mjs) has no type %d"
                                 % (d.full_name, f.name, f.type))
            field = {"name": f.name, "number": f.number, "type": _TYPES[f.type],
                     "repeated": f.label == f.LABEL_REPEATED}
            if f.message_type is not None:
                field["of"] = name(f.message_type)
            if f.enum_type is not None:
                field["of"] = name(f.enum_type)
            fields.append(field)
        messages[name(d)] = fields
        for e in d.enum_types:
            add_enum(e)
        for m in d.nested_types:
            add_message(m)

    for d in pb.DESCRIPTOR.message_types_by_name.values():
        add_message(d)
    for d in pb.DESCRIPTOR.enum_types_by_name.values():
        add_enum(d)
    methods = {n: {"request": name(req.DESCRIPTOR), "reply": name(rep.DESCRIPTOR), "stream": s}
               for n, (req, rep, s) in _methods(pb).items()}
    return {"service": service_name(pb), "methods": methods, "messages": messages,
            "enums": enums}


class Service:
    """The calls of console.proto.

    ``info`` returns the fields of Info that the robot's description gives
    (a dict), ``world_map`` the fields of Map or None; ``camera`` is a
    console_camera.Camera, or None.
    """

    def __init__(self, pb, console, info=dict, world_map=lambda: None, camera=None):
        self.pb = pb
        self.console = console
        self.info = info
        self.world_map = world_map
        self.camera = camera
        self.closed = threading.Event()

    def _reply(self, result):
        return self.pb.Reply(ok=result[0], note=result[1])

    def _point(self, p):
        return self.pb.Point(x=p[0], y=p[1], z=p[2])

    def GetInfo(self, request, context):
        info = dict(self.info())
        waypoints = info.pop("mission_waypoints", [])
        aerial = info.get("robot_type") == "aerial"
        reply = self.pb.Info(teleop_frame=self.pb.WORLD if aerial else self.pb.BODY, **info)
        reply.mission_waypoints.extend(self._point(p) for p in waypoints)
        return reply

    def _state(self):
        s = self.console.state()
        route = s["route"]
        state = self.pb.State(
            stamp=s["stamp"], odom_ok=s["odom_ok"], position=self._point(s["position"]),
            yaw=s["yaw"], speed=s["speed"], climb=s["climb"], turn=s["turn"],
            mission_state=s["mission_state"], mission_active=s["mission_active"],
            manual=s["manual"], blocked=s["blocked"],
            camera=self.camera is not None and self.camera.fresh())
        state.route.status = route["status"]
        state.route.waypoints.extend(self._point(p) for p in route["waypoints"])
        state.route.reached = route["reached"]
        state.route.note = route["note"]
        if s["goal"] is not None:
            state.has_goal = True
            state.goal.CopyFrom(self._point(s["goal"]))
        if s["contacts"] is not None:
            state.has_contacts = True
            state.contacts = s["contacts"]
        return state

    def StreamState(self, request, context):
        period = 1.0 / min(request.rate or 10.0, 50.0)
        while context.is_active() and not self.closed.is_set():
            yield self._state()
            time.sleep(period)

    def StartMission(self, request, context):
        return self._reply(self.console.start_mission())

    def SendWaypoints(self, request, context):
        return self._reply(self.console.send_waypoints(
            [(p.x, p.y, p.z) for p in request.points]))

    def Stop(self, request, context):
        return self._reply(self.console.stop())

    def Teleop(self, request, context):
        return self._reply(self.console.teleop(
            request.forward, request.sideways, request.turn))

    def GetMap(self, request, context):
        return self.pb.Map(**(self.world_map() or {}))

    def StreamImage(self, request, context):
        period = 1.0 / min(request.rate or 10.0, 30.0)
        sent = 0
        while context.is_active() and not self.closed.is_set():
            image = self.camera.latest() if self.camera is not None else None
            if image is not None and image[0] != sent:
                sent = image[0]
                yield self.pb.Image(**image[1])
            time.sleep(period)


def serve(pb, service, host="127.0.0.1", port=50051, streams=16):
    """Starts the gRPC server; returns it and the port it listens on."""
    handlers = {}
    for name, (request, reply, stream) in _methods(pb).items():
        make = grpc.unary_stream_rpc_method_handler if stream else \
            grpc.unary_unary_rpc_method_handler
        handlers[name] = make(getattr(service, name), request_deserializer=request.FromString,
                              response_serializer=reply.SerializeToString)
    # A state stream holds a thread for as long as it lasts
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=streams + 8))
    server.add_generic_rpc_handlers(
        (grpc.method_handlers_generic_handler(service_name(pb), handlers),))
    port = server.add_insecure_port("%s:%d" % (host, port))
    if port == 0:
        raise RuntimeError("cannot listen on %s for gRPC" % host)
    server.start()
    return server, port


class Client:
    """The service's calls for a Python program:

      pb = console_rpc.load_proto(".../console.proto")
      console = console_rpc.Client(pb, "127.0.0.1:50051")
      console.SendWaypoints(pb.Waypoints(points=[pb.Point(x=2.0, y=1.0)]))
      for state in console.StreamState(pb.StateRequest(rate=5)): ...
    """

    def __init__(self, pb, address):
        self.channel = grpc.insecure_channel(address)
        for name, (request, reply, stream) in _methods(pb).items():
            make = self.channel.unary_stream if stream else self.channel.unary_unary
            setattr(self, name, make("/%s/%s" % (service_name(pb), name),
                                     request_serializer=request.SerializeToString,
                                     response_deserializer=reply.FromString))

    def close(self):
        self.channel.close()
