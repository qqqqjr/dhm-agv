"""轻量日志封装, 接口兼容 loguru 的 logger.info/warning/error/debug。

背景: 原检测库顶层 `from loguru import logger`, 而部分 ARM 板没有 pip / 无法联网,
装不上第三方包会导致 import 直接失败。

这里用标准库 logging 提供一个等价实现(支持 loguru 风格的"多参数自动拼接"),
使核心检测只依赖 OpenCV + NumPy。
"""
import logging
import sys

_logger = logging.getLogger('apriltag_python')
if not _logger.handlers:
    _handler = logging.StreamHandler(sys.stderr)
    _handler.setFormatter(logging.Formatter('[%(levelname)s] %(message)s'))
    _logger.addHandler(_handler)
    _logger.setLevel(logging.INFO)


class _CompatLogger:
    """把 loguru 风格的 logger.info(a, b, c) 转成拼接后的一行日志。"""

    @staticmethod
    def _join(args):
        return ' '.join(str(a) for a in args)

    def info(self, *args):
        _logger.info(self._join(args))

    def warning(self, *args):
        _logger.warning(self._join(args))

    def error(self, *args):
        _logger.error(self._join(args))

    def debug(self, *args):
        _logger.debug(self._join(args))

    def success(self, *args):
        _logger.info(self._join(args))


logger = _CompatLogger()
