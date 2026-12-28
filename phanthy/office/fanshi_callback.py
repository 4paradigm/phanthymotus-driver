"""Fanshi+ group robot callbacks, served by the existing Office driver."""
import base64
import hmac
import json
import re
from typing import NamedTuple
from urllib.parse import parse_qs


CALLBACK_PREFIX = "/fanshi/callback/"
MAX_CALLBACK_BYTES = 256 * 1024


def _decode64(value):
    return base64.b64decode(value + b"=" * (-len(value) % 4), altchars=b"-_", validate=True)


class Binding(NamedTuple):
    account: str
    path_key: str
    aes_key: bytes

    @classmethod
    def from_config(cls, args):
        account, path_key, aes = (args.get(key, "") for key in
                                  ("robot_account", "callback_key", "encoding_aes_key"))
        if (account, path_key, aes) == ("", "", ""):
            return None  # No callback binding configured.
        if not (isinstance(account, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", account)
                and isinstance(path_key, str) and re.fullmatch(r"[A-Za-z0-9_-]{32,128}", path_key)
                and isinstance(aes, str) and len(aes) <= 44):
            raise ValueError("请同时填写机器人账号、32–128 位回调路径密钥和 EncodingAESKey。")
        try:
            key = _decode64(aes.encode("ascii"))
            if len(key) not in (16, 24, 32):
                raise ValueError()
        except ValueError:
            raise ValueError("EncodingAESKey 必须是有效的 Base64 编码 AES 密钥。") from None
        return cls(account, path_key, key)

    def matches(self, path):
        return hmac.compare_digest(path, CALLBACK_PREFIX + self.account + "/" + self.path_key)


def _decrypt(encrypted, key):
    from cryptography.hazmat.primitives import padding
    from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

    # The platform specifies Base64 over AES/ECB with PKCS#7 padding.
    # The separate secret callback URL authenticates the request before decryption.
    ciphertext = _decode64(encrypted.strip())
    decryptor = Cipher(algorithms.AES(key), modes.ECB()).decryptor()
    padded = decryptor.update(ciphertext) + decryptor.finalize()
    unpadder = padding.PKCS7(128).unpadder()
    return unpadder.update(padded) + unpadder.finalize()


def decode_event(encrypted, key):
    event = json.loads(_decrypt(encrypted, key).decode("utf-8"))
    if not isinstance(event, dict):
        raise ValueError("invalid event")
    return event


def group_message(event, group_id):
    """Return one bounded message for this group or None for unrelated events."""
    if event.get("eventtype") != "MESSAGE_RECEIVE" or str(event.get("groupid")) != str(group_id):
        return None
    message = event.get("message")
    if not isinstance(message, dict):
        raise ValueError("missing message")
    header, body = message.get("header"), message.get("body")
    if not isinstance(header, dict) or not isinstance(body, list):
        raise ValueError("invalid message")
    if header.get("totype") != "GROUP" or str(header.get("toid")) != str(group_id):
        return None
    sender = header.get("fromuserid")
    msg_id = header.get("messageid")
    if (not isinstance(sender, str) or not 1 <= len(sender) <= 128
            or type(msg_id) not in (str, int) or not 1 <= len(str(msg_id)) <= 128):
        raise ValueError("missing message identity")
    # Message IDs can exceed JavaScript's safe integer range. Keep their exact text.
    text = "".join(item["content"] for item in body if isinstance(item, dict)
                   and item.get("type") == "TEXT" and isinstance(item.get("content"), str))
    types = sorted({item["type"] for item in body if isinstance(item, dict)
                    and item.get("type") in ("TEXT", "AT", "LINK", "IMAGE")})
    return {"message_id": str(msg_id), "group_id": str(group_id), "from_userid": sender,
            "text": text[:8192], "text_truncated": len(text) > 8192, "types": types}


def _echo(params):
    values = parse_qs(params, keep_blank_values=True, max_num_fields=32).get("echostr")
    if values is None:
        return None
    if len(values) != 1 or not 0 < len(values[0]) <= 2048:
        raise ValueError("invalid echo")
    return values[0].encode("utf-8")


def handle_callback(handler, plugin):
    """Return a plain-text response; the platform checks the exact echostr bytes."""
    def reply(status, data=b""):
        handler.send_response(status)
        handler.send_header("Content-Type", "text/plain; charset=utf-8")
        handler.send_header("Cache-Control", "no-store")
        handler.send_header("Content-Length", str(len(data)))
        handler.end_headers()
        if data:
            handler.wfile.write(data)

    path, _, query = handler.path.partition("?")
    if not path.isascii() or not (snapshot := plugin.callback_binding(path)):
        return reply(404)
    binding, generation = snapshot
    try:
        sizes = handler.headers.get_all("Content-Length", [])
        if (handler.headers.get("Transfer-Encoding") or len(sizes) > 1
                or (sizes and not re.fullmatch(r"[0-9]{1,12}", sizes[0]))):
            return reply(400)
        size = int(sizes[0]) if sizes else 0
        if size > MAX_CALLBACK_BYTES:
            return reply(413)
        echo = _echo(query)
        if echo is not None:
            return reply(200, echo)
        if handler.command != "POST" or not size:
            return reply(400)
        handler.connection.settimeout(5)
        raw = handler.rfile.read(size)
        if len(raw) != size:
            return reply(400)
        if handler.headers.get_content_type() == "application/x-www-form-urlencoded":
            echo = _echo(raw.decode("ascii"))
            if echo is not None:
                return reply(200, echo)
        event = decode_event(raw, binding.aes_key)
        return reply(plugin.accept_callback(generation, event))
    except (ValueError, RecursionError, TimeoutError):
        return reply(400)


def callback_handler(base_handler, receiver):
    """Route this Office HTTP handler’s private callback paths to the sensor."""
    class CallbackHandler(base_handler):
        def log_message(self, fmt, *args):
            # Callback URLs contain a routing secret, including during echostr verification.
            if CALLBACK_PREFIX not in getattr(self, "requestline", ""):
                super().log_message(fmt, *args)

        def _callback(self):
            handle_callback(self, receiver())

        def do_GET(self):
            if self.path.startswith(CALLBACK_PREFIX):
                return self._callback()
            super().do_GET()

        def do_POST(self):
            if self.path.startswith(CALLBACK_PREFIX):
                return self._callback()
            super().do_POST()

    return CallbackHandler
