#pragma once
#include <QString>
#include <QByteArray>
#include <QList>
#include <QDebug>
#include <stdint.h>
#include <string.h>
#include "appdefs.h"
#define addToLog(a,b) do{}while(0)
#define errorOut() qWarning()
extern bool stopDRM;
extern unsigned int txTransportID;
