/**
 * @file logger.hpp
 * @brief Logger class declaration for YDLidar SDK.
 *
 * @version 0.1
 * @author Nikita Bulaev, Grovety Inc, agency@grovety.com
 * @copyright Copyright (c) 2024-2025, Vishwam corp.
 */
#pragma once

#include <atomic>
#include <chrono>
#include <format>
#include <mutex>
#include <string>
#include <utility>

/** @brief ydlidar */
namespace ydlidar {
/** @brief ydlidar core */
namespace core {
    namespace Log {
        enum Facility {
            EMERG   = 0, /*!< Emergency: system is unusable */
            ALERT   = 1, /*!< Alert: action must be taken immediately */
            CRIT    = 2, /*!< Critical: critical conditions */
            ERR     = 3, /*!< Error: error conditions */
            WARNING = 4, /*!< Warning: warning conditions */
            NOTICE  = 5, /*!< Notice: normal but significant condition */
            INFO    = 6, /*!< Informational: informational messages */
            DEBUG   = 7, /*!< Debug: debug-level messages */
        };

        /**
         * @brief Callback function to send logs to except of console output
         *
         * @param[in] facility Facility level
         * @param[in] msg      Log message
         */
        typedef void (*LogCallback)(enum Facility facility, const std::string &msg);

        class Logger {
          private:
            const std::string          _ident;       /*!< Identifier for the log messages */
            std::atomic<enum Facility> _maxFacility; /*!< Maximum facility level to log */

          protected:
          public:
            Logger() = delete;

            /**
             * @brief Construct a new Logger object
             *
             * @param ident       Identifier for the log messages
             * @param maxFacility Maximum facility level to log
             */
            explicit Logger(const std::string &ident, enum Facility maxFacility);

            ~Logger();

            void msg(enum Facility facility, const std::string &msg);

            void emerg(const std::string &msg);
            void alert(const std::string &msg);
            void critical(const std::string &msg);
            void error(const std::string &msg);
            void warning(const std::string &msg);
            void notice(const std::string &msg);
            void info(const std::string &msg);
            void debug(const std::string &msg);

            /**
             * @brief Whether a message of the facility is logged at the current level
             *
             * @param[in] facility Facility level
             */
            bool enabled(enum Facility facility) const {
                return facility <= _maxFacility.load(std::memory_order_relaxed);
            }

            /**
             * @brief Format and log a message; the formatting is skipped when the level is filtered out
             *
             * The format string is checked at compile time (std::format_string). A message without arguments goes to
             * the std::string overloads and is never parsed as a format string.
             *
             * @param[in] facility Facility level
             * @param[in] format   Format string
             * @param[in] args     Arguments
             */
            template <class... Args>
            void log(enum Facility facility, std::format_string<Args...> format, Args &&...args) {
                if (!enabled(facility)) {
                    return;
                }

                msg(facility, std::format(format, std::forward<Args>(args)...));
            }

            template <class... Args>
            void emerg(std::format_string<Args...> format, Args &&...args) {
                log(EMERG, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void alert(std::format_string<Args...> format, Args &&...args) {
                log(ALERT, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void critical(std::format_string<Args...> format, Args &&...args) {
                log(CRIT, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void error(std::format_string<Args...> format, Args &&...args) {
                log(ERR, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void warning(std::format_string<Args...> format, Args &&...args) {
                log(WARNING, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void notice(std::format_string<Args...> format, Args &&...args) {
                log(NOTICE, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void info(std::format_string<Args...> format, Args &&...args) {
                log(INFO, format, std::forward<Args>(args)...);
            }

            template <class... Args>
            void debug(std::format_string<Args...> format, Args &&...args) {
                log(DEBUG, format, std::forward<Args>(args)...);
            }

            /**
             * @brief Set maximum facility level to log
             *
             * @param facility Facility level
             */
            void setFacility(enum Facility facility);

            /**
             * @brief Set callback function to send logs to except of console output
             *
             * @param[in] callback Callback function
             */
            static void setCallback(LogCallback callback);

            /**
             * @brief Convert facility level to string
             *
             * @param[in] facility Facility level
             *
             * @return std::string Facility level as string
             */
            static const std::string facilityToString(enum Facility facility);

            /**
             * @brief Get faciliti msg color
             *
             * @param[in] facility Facility level
             *
             * @return std::string Color code
             */
            static const std::string facilityToColor(enum Facility facility);
        };
    };  // namespace Log
}  // namespace core
}  // namespace ydlidar
