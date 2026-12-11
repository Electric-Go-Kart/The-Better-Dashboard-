#pragma once

#include <QJsonObject>
#include <cmath>

namespace LatencyProtocol {
inline bool id(const QJsonObject &object, QString &session, qint64 &seq)
{
    const QJsonValue sessionValue = object.value("session");
    const QJsonValue seqValue = object.value("seq");
    if (!sessionValue.isString() || !seqValue.isDouble())
        return false;
    session = sessionValue.toString();
    const double n = seqValue.toDouble();
    if (session.isEmpty() || session.size() > 256 || !std::isfinite(n)
        || n < 0 || n > 9007199254740991.0 || std::floor(n) != n)
        return false;
    seq = static_cast<qint64>(n);
    return true;
}
}
