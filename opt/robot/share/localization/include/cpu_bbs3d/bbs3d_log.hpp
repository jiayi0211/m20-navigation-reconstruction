#pragma once

#ifdef ENABLE_LOG
#include "log4cplus_dr/dr_logger.hpp"
#define BBS_LOG_TRACE(logger, format, ...) (logger)->trace(format, ##__VA_ARGS__)
#define BBS_LOG_DEBUG(logger, format, ...) (logger)->debug(format, ##__VA_ARGS__)
#define BBS_LOG_INFO(logger, format, ...) (logger)->info(format, ##__VA_ARGS__)
#define BBS_LOG_WARN(logger, format, ...) (logger)->warn(format, ##__VA_ARGS__)
#define BBS_LOG_ERROR(logger, format, ...) (logger)->error(format, ##__VA_ARGS__)
#else
#define BBS_LOG_TRACE(logger, format, ...) ((void)0)
#define BBS_LOG_DEBUG(logger, format, ...) ((void)0)
#define BBS_LOG_INFO(logger, format, ...) ((void)0)
#define BBS_LOG_WARN(logger, format, ...) ((void)0)
#define BBS_LOG_ERROR(logger, format, ...) ((void)0)
#endif
