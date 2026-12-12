/*
 * Copyright (c) 2021-2026 dresden elektronik ingenieurtechnik gmbh.
 * All rights reserved.
 *
 * The software in this package is published under the terms of the BSD
 * style license a copy of which has been included with this distribution in
 * the LICENSE.txt file.
 *
 */

#include <QIODevice>
#include <QTimeZone>
#include "deconz/u_assert.h"
#include "device_access_fn.h"
#include "device_descriptions.h"
#include "device_js/device_js.h"
#include "ias_zone.h"
#include "resource.h"
#include "zcl/zcl.h"


#define CMD_ID_ANY 0x100
#define TIME_CLUSTER_ID     0x000A

#define TIME_ATTRID_TIME                    0x0000
#define TIME_ATTRID_LOCAL_TIME              0x0007
#define TIME_ATTRID_LAST_SET_TIME           0x0008

/*
    Documentation for manufacturer specific Tuya cluster (0xEF00)

        https://developer.tuya.com/en/docs/iot-device-dev/tuya-zigbee-universal-docking-access-standard?id=K9ik6zvofpzql

    Tuya ZCL insights

        https://github.com/TuyaInc/tuya_zigbee_sdk/blob/master/silicon_labs_zigbee/include/zigbee_attr.h

    Basic cluster (0x0000)
    -------------

    0x0001 Application version:: 0b 01 00 0001 = 1.0.1 ie 0x41 for 1.0.1

    0x0004 Manufacturer name:  XXX…XXX (16 bytes in length, consisting of an 8-byte prefix and an 8-byte PID)
                               0-7 bytes: _ TZE600_
                               8-16 bytes: PID (created and provided by the product manager in the platform or self-service)

    Tuya cluster (0xEF00)
    ---------------------

    https://developer.tuya.com/en/docs/iot-device-dev/tuya-zigbee-universal-docking-access-standard?id=K9ik6zvofpzql

    Zigbee generic docking is suitable for scenarios where the Zigbee standard protocol is not supported or not very suitable.

    ZDP Simple Descriptor Device Id (0x0051)

    Frame control for outgoing commands:

        deCONZ::ZclFCClusterCommand
        deCONZ::ZclFCDirectionClientToServer
        deCONZ::ZclFCDisableDefaultResponse

    DP data format
    --------------

    DPID  U8        Datapoint serial number
    Type  U8        Datatype in value

          Name  Id   Length
          ------------------------------
          raw     0x00
          bool    0x01
          value   0x02
          string  0x03
          enum    0x04
          bitmap  0x05

    Length U16      Length of Value
    Value  1/2/4/N  The value as big endian


    ZCL Payload of comamnds
    -----------------------

    Example MoesGo switch TY_DATA_REPORT

    00 4c        sequence number
    02           DPID
    02           Type: Value
    00 04        Length: 4
    00 00 00 15

*/
#define TUYA_CLUSTER_ID 0xEF00

enum TuyaCommandId : unsigned char
{
    TY_DATA_REQUEST              = 0x00,
    TY_DATA_RESPONSE             = 0x01,
    TY_DATA_REPORT               = 0x02,
    TY_DATA_QUERY                = 0x03,
    TY_DATA_STATUS_SEARCH        = 0x06,
    TUYA_MCU_VERSION_REQ         = 0x10,
    TUYA_MCU_VERSION_RSP         = 0x11,
    TUYA_MCU_OTA_NOTIFY          = 0x12,
    TUYA_MCU_OTA_BLOCK_DATA_REQ  = 0x13,
    TUYA_MCU_OTA_BLOCK_DATA_RSP  = 0x14,
    TUYA_MCU_OTA_RESULT          = 0x15,
    TUYA_MCU_SYNC_TIME           = 0x24
};

enum TuyaDataType : unsigned char
{
    TuyaDataTypeRaw              = 0x00,
    TuyaDataTypeBool             = 0x01,
    TuyaDataTypeValue            = 0x02,
    TuyaDataTypeString           = 0x03,
    TuyaDataTypeEnum             = 0x04,
    TuyaDataTypeBitmap           = 0x05
};

enum DA_Constants
{
    BroadcastEndpoint = 255, //! Accept incoming commands from any endpoint.
    AutoEndpoint = 0 //! Use src/dst endpoint of the related Resource (uniqueid).
};

struct ParseFunction
{
    ParseFunction(const std::string &_name, const int _arity, ParseFunction_t _fn) :
        name(_name),
        arity(_arity),
        fn(_fn)
    { }
    std::string name;
    int arity = 0; // number of parameters given by the device description file
    ParseFunction_t fn = nullptr;
};

struct ReadFunction
{
    ReadFunction(const std::string &_name, const int _arity, ReadFunction_t _fn) :
        name(_name),
        arity(_arity),
        fn(_fn)
    { }
    std::string name;
    int arity = 0; // number of parameters given by the device description file
    ReadFunction_t fn = nullptr;
};

struct WriteFunction
{
    WriteFunction(const std::string &_name, const int _arity, WriteFunction_t _fn) :
        name(_name),
        arity(_arity),
        fn(_fn)
    { }
    std::string name;
    int arity = 0; // number of parameters given by the device description file
    WriteFunction_t fn = nullptr;
};

quint8 zclNextSequenceNumber(); // todo defined in de_web_plugin_private.h
uint8_t DEV_ResolveDestinationEndpoint(uint64_t extAddr, uint8_t hintEp, uint16_t cluster, uint8_t frameControl); // device.h

/*! Helper to get an unsigned int from \p var which might be a number or string value.

   \param var - Holds the string or number.
   \param max – Upper bound of the allowed value.
   \param ok – true if var holds and uint which is <= \p max.
 */
uint variantToUint(const QVariant &var, size_t max, bool *ok)
{
    Q_ASSERT(ok);
    *ok = false;

    if (var.isNull())
    {
        return 0;
    }

    const auto val = var.toString().toUInt(ok, 0);
    *ok = *ok && val <= max;

    return *ok ? val : 0;
}

/*! Extracts common ZCL parameters from an object.
 */
static ZCL_Param getZclParam(const QVariantMap &param)
{
    ZCL_Param result{};

    if (!param.contains(QLatin1String("cl")))
    {
        return result;
    }

    bool ok = true;

    result.endpoint = param.contains("ep") ? variantToUint(param["ep"], UINT8_MAX, &ok) : quint8(AutoEndpoint);

    const auto cl = param[QLatin1String("cl")];
    if (cl.type() == QVariant::List)
    {
        for (const auto &c : cl.toList())
        {
            if (result.clusterCount >= ZCL_Param::MaxClusters)
                break;
            bool ok2 = false;
            const uint16_t val = variantToUint(c, UINT16_MAX, &ok2);
            if (ok2)
            {
                result.clusterIds[result.clusterCount++] = val;
            }
        }
        if (result.clusterCount == 0)
        {
            ok = false;
        }
    }
    else
    {
        result.clusterIds[0] = ok ? variantToUint(cl, UINT16_MAX, &ok) : 0;
        result.clusterCount = ok ? 1 : 0;
    }

    result.manufacturerCode = ok && param.contains("mf") ? variantToUint(param["mf"], UINT16_MAX, &ok) : 0;

    if (param.contains(QLatin1String("cmd"))) // optional
    {
        if (param["cmd"].toString() == QLatin1String("any"))
        {
            result.commandId = CMD_ID_ANY;
            result.hasCommandId = 1;
        }
        else
        {
            result.commandId = variantToUint(param["cmd"], UINT32_MAX, &ok);
            result.hasCommandId = ok ? 1 : 0;
        }
    }
    else
    {
        result.hasCommandId = 0;
    }

    if (param.contains(QLatin1String("fc"))) // optional
    {
        result.frameControl = (uint8_t)variantToUint(param["fc"], UINT8_MAX, &ok);
        result.hasFrameControl = ok ? 1 : 0;
    }
    else
    {
        result.frameControl = 0;
        result.hasFrameControl = 0;
    }

    const auto ignoreSeqno = QLatin1String("noseq");
    if (param.contains(ignoreSeqno))
    {
        result.ignoreResponseSeq = param.value(ignoreSeqno).toBool() ? 1 : 0;
    }
    else
    {
        result.ignoreResponseSeq = 0;
    }

    result.attributeCount = 0;
    const auto attr = param[QLatin1String("at")]; // optional

    if (!ok)
    { }
    else if (attr.type() == QVariant::String)
    {
        result.attributes[result.attributeCount] = variantToUint(attr, UINT16_MAX, &ok);
        result.attributeCount = 1;
    }
    else if (attr.type() == QVariant::List)
    {
        const auto arr = attr.toList();
        for (const auto &at : arr)
        {
            if (result.attributeCount == ZCL_Param::MaxAttributes)
            {
                break;
            }

            if (ok && at.type() == QVariant::String)
            {
                result.attributes[result.attributeCount] = variantToUint(at, UINT16_MAX, &ok);
                result.attributeCount++;
            }
        }

        ok = result.attributeCount == size_t(arr.size());
    }
    else if (param["eval"].toString().contains("Attr")) // guard against missing "at"
    {
        ok = false;
    }

    result.valid = ok;

    return result;
}

quint8 resolveAutoEndpoint(const Resource *r)
{
    quint8 result = AutoEndpoint;

    U_ASSERT(r);
    if (r)
    {
        const ResourceItem *itemUniqueId = r->item(RAttrUniqueId);

        U_ASSERT(itemUniqueId);
        if (itemUniqueId)
        {
            // hack to get endpoint. todo find better solution
            const auto ls = itemUniqueId->toString().split('-', SKIP_EMPTY_PARTS);
            if (ls.size() >= 2)
            {
                bool ok = false;
                uint ep = ls[1].toUInt(&ok, 16);
                if (ok && ep < BroadcastEndpoint)
                {
                    result = ep;
                }
            }
        }
    }

    return result;
}

/*! Evaluates an items Javascript expression for a received attribute.
 */
bool evalZclAttribute(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, int attrIndex, const deCONZ::ZclAttribute &attr, const QVariant &parseParameters)
{
    bool ok = false;
    const auto &zclParam = item->zclParam();

    for (size_t i = 0; i < zclParam.attributeCount; i++)
    {
        if (zclParam.attributes[i] == attr.id())
        {
            ok = true;
            break;
        }
    }

    if (!ok)
    {
        return false;
    }

    const auto expr = parseParameters.toMap()["eval"].toString();

    if (!expr.isEmpty())
    {
        DeviceJs &engine = *DeviceJs::instance();
        engine.reset();
        engine.setResource(r);
        engine.setItem(item);
        engine.setZclAttribute(attrIndex, attr);
        engine.setZclFrame(zclFrame);
        engine.setApsIndication(ind);

        if (engine.evaluate(expr) == JsEvalResult::Ok)
        {
            const auto res = engine.result();
            if (res.isValid())
            {
                DBG_Printf(DBG_DDF, "%s/%s expression: %s --> %s\n", r->item(RAttrUniqueId)->toCString(), item->descriptor().suffix, qPrintable(expr), qPrintable(res.toString()));

                // item->setValue(res, ResourceItem::SourceDevice);
                return true;
            }
        }
        else
        {
            DBG_Printf(DBG_DDF, "failed to evaluate expression for %s/%s: %s, err: %s\n", r->item(RAttrUniqueId)->toCString(), item->descriptor().suffix, qPrintable(expr), qPrintable(engine.errorString()));
        }
    }
    return false;
}

/*! Evaluates an items Javascript expression for a received ZCL frame.
 */
bool evalZclFrame(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    const auto expr = parseParameters.toMap()["eval"].toString();

    if (!expr.isEmpty())
    {
        DeviceJs &engine = *DeviceJs::instance();
        engine.reset();
        engine.setResource(r);
        engine.setItem(item);
        engine.setZclFrame(zclFrame);
        engine.setApsIndication(ind);

        if (engine.evaluate(expr) == JsEvalResult::Ok)
        {
            const auto res = engine.result();
            if (res.isValid())
            {
                if (DBG_IsEnabled(DBG_DDF))
                {
                    DBG_Printf(DBG_DDF, "expression: %s --> %s\n", qPrintable(expr), qPrintable(res.toString()));
                }
                return true;
            }
        }
        else
        {
            DBG_Printf(DBG_DDF, "failed to evaluate expression for %s/%s: %s, err: %s\n", qPrintable(r->item(RAttrUniqueId)->toString()), item->descriptor().suffix, qPrintable(expr), qPrintable(engine.errorString()));
        }
    }
    return false;
}

/*! A general purpose function to map number values of a source item to a string which is stored in \p item .

    The item->parseParameters() is expected to be an object (given in the device description file).
    {"fn": "numtostr", "srcitem": suffix, "op": operator, "to": array}
    - srcitem: the suffix of the source item which holds the numeric value
    - op: (lt | le | eq | gt | ge) the operator used to match the 'to' array
    - to: [number, string, [number, string], ...] an sorted array to map 'number -> string' with the given operator

    Example: { "parse": {"fn": "numtostr", "srcitem": "state/airqualityppb", "op": "le", "to": [65, "good", 65535, "bad"] }
 */
bool parseNumericToString(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    Q_UNUSED(ind)
    Q_UNUSED(zclFrame)
    bool result = false;

    ResourceItem *srcItem = nullptr;
    const auto map = parseParameters.toMap();

    enum Op { OpNone, OpLessThan, OpLessEqual, OpEqual, OpGreaterThan, OpGreaterEqual };
    Op op = OpNone;

    if (!item->parseFunction()) // init on first call
    {
        if (item->descriptor().type != DataTypeString)
        {
            return result;
        }

        if (!map.contains(QLatin1String("to")) || !map.contains(QLatin1String("op")) || !map.contains(QLatin1String("srcitem")))
        {
            return result;
        }

        item->setParseFunction(parseNumericToString);
    }

    ResourceItemDescriptor rid;
    if (!getResourceItemDescriptor(map["srcitem"].toString(), rid))
    {
        return result;
    }

    srcItem = r->item(rid.suffix);
    if (!srcItem)
    {
        return result;
    }

    if (!(srcItem->needPushChange() || srcItem->needPushSet()))
    {
        return result; // only update if needed
    }

    {
        const auto opString = map[QLatin1String("op")].toString();

        if      (opString == QLatin1String("le")) { op = OpLessEqual; }
        else if (opString == QLatin1String("lt")) { op = OpLessThan; }
        else if (opString == QLatin1String("eq")) { op = OpEqual; }
        else if (opString == QLatin1String("ge")) { op = OpGreaterEqual; }
        else if (opString == QLatin1String("gt")) { op = OpGreaterThan; }
        else
        {
            return result;
        }
    }

    const qint64 num = srcItem->toNumber();
    const auto to = map["to"].toList();

    if (to.size() & 1)
    {
        return result; // array size must be even
    }

    auto i = std::find_if(to.cbegin(), to.cend(), [num, op](const QVariant &var)
    {
        if (var.type() == QVariant::Double || var.type() == QVariant::LongLong)
        {
            if (op == OpLessEqual)    { return num <= var.toInt(); }
            if (op == OpLessThan)     { return num < var.toInt();  }
            if (op == OpEqual)        { return num == var.toInt(); }
            if (op == OpGreaterEqual) { return num >= var.toInt(); }
            if (op == OpGreaterThan)  { return num > var.toInt();  }
        }
        return false;
    });

    // DBG_Printf(DBG_DDF, "%s/%s numtostr: %s %lld --> %d\n", r->item(RAttrUniqueId)->toCString(), item->descriptor().suffix, srcItem->descriptor().suffix, num, i - to.cbegin());

    if (i != to.cend())
    {
        i++; // point next element (string)

        if (i != to.cend() && i->type() == QVariant::String)
        {
            const QString str = i->toString();
            if (!str.isEmpty())
            {
                DBG_Printf(DBG_DDF, "%s/%s numtostr: %s %lld --> %s\n", r->item(RAttrUniqueId)->toCString(), item->descriptor().suffix, srcItem->descriptor().suffix, num, qPrintable(str));
                item->setValue(str);
                item->setLastZclReport(srcItem->lastZclReport()); // Treat as report
                result = true;
            }
        }
    }

    if (result)
    {
        DeviceJS_ResourceItemValueChanged(item);
    }

    return result;
}

/*! A generic function to parse ZCL values from read/report commands.
    The item->parseParameters() is expected to be an object (given in the device description file).

    {"fn": "zcl:attr", "ep": endpoint, "cl": clusterId, "mf": manufacturerCode, "at": attributeId, "eval": expression}

    - endpoint: (optional) 255 means any endpoint, 0 means auto selected from the related resource, defaults to 0
    - clusterId: string hex value
    - manufacturerCode: (optional) string hex value
    - attributeId: string hex value or array of string hex values
    - expression: Javascript expression to transform the attribute value to the Item value

    Example: { "parse": {"fn": "zcl:attr", "ep:" 1, "cl": "0x0402", "at": "0x0000", "eval": "Attr.val + R.item('config/offset').val" } }

    TODO: move code to parse a ZCL command to separate function.

    Exmaple: { "parse": {"fn": "zcl:cmd", "ep": 2, "cl": "0xfc00", "mf", "0x100b", "script": "fc00_buttonevent.js" } }
 */
bool parseZclAttribute(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    bool result = false;

    if (!item->parseFunction()) // init on first call
    {
        Q_ASSERT(!parseParameters.isNull());
        if (parseParameters.isNull())
        {
            return result;
        }

        ZCL_Param param = getZclParam(parseParameters.toMap());

        Q_ASSERT(param.valid);
        if (!param.valid)
        {
            return result;
        }

        if (param.hasCommandId)
        {
            if (param.commandId == CMD_ID_ANY)
            {

            }
            else if (param.commandId != zclFrame.commandId())
            {
                return result;
            }
        }
        else if (!param.hasCommandId && param.attributeCount == 0)
        {
            // catch all handler
        }
        else if (!param.hasCommandId && zclFrame.commandId() != deCONZ::ZclReadAttributesResponseId && zclFrame.commandId() != deCONZ::ZclReportAttributesId)
        {
            return result;
        }

        if (param.manufacturerCode != zclFrame.manufacturerCode())
        {
            return result;
        }

        if (param.endpoint == AutoEndpoint)
        {
            param.endpoint = resolveAutoEndpoint(r);

            if (param.endpoint == AutoEndpoint)
            {
                return result;
            }
        }

        item->setParseFunction(parseZclAttribute);
        item->setZclProperties(param);
    }

    const auto &zclParam = item->zclParam();

    if (ind.clusterId() != zclParam.clusterIds[0])
    {
        return result;
    }
    
    if (!zclParam.hasCommandId &&
         zclFrame.isProfileWideCommand() &&
         zclFrame.commandId() != deCONZ::ZclReadAttributesResponseId &&
         zclFrame.commandId() != deCONZ::ZclReportAttributesId)
    {
        return result;
    }
    
    if (zclParam.manufacturerCode != zclFrame.manufacturerCode())
    {
        return result;
    }

    if (zclParam.endpoint < BroadcastEndpoint && zclParam.endpoint != ind.srcEndpoint())
    {
        return result;
    }

    if (zclParam.attributeCount == 0) // attributes are optional
    {
        if (zclParam.hasCommandId)
        {
            if (zclParam.commandId == CMD_ID_ANY)
            {

            }
            else if (zclParam.commandId != zclFrame.commandId())
            {
                return result;
            }
        }
        
        if (evalZclFrame(r, item, ind, zclFrame, parseParameters))
        {
            result = true;
        }
        return result;
    }

    if (zclFrame.payload().isEmpty() && zclParam.attributeCount > 0)
    {
        return result;
    }

    QDataStream stream(zclFrame.payload());
    stream.setByteOrder(QDataStream::LittleEndian);

    int attrIndex = -1;
    while (!stream.atEnd())
    {
        quint16 attrId;
        quint8 status;
        quint8 dataType;

        stream >> attrId;
        attrIndex++;

        if (zclFrame.commandId() == deCONZ::ZclReadAttributesResponseId)
        {
            stream >> status;
            if (status != deCONZ::ZclSuccessStatus)
            {
                continue;
            }
        }

        stream >> dataType;
        deCONZ::ZclAttribute attr(attrId, dataType, QLatin1String(""), deCONZ::ZclReadWrite, true);

        if (!attr.readFromStream(stream))
        {
            break;
        }

        if (evalZclAttribute(r, item, ind, zclFrame, attrIndex, attr, parseParameters))
        {
            if (zclFrame.commandId() == deCONZ::ZclReportAttributesId)
            {
                item->setLastZclReport(deCONZ::steadyTimeRef().ref);
            }
            result = true;
        }
    }

    return result;
}

/*! A generic function to parse Tuya private cluster values from response/report commands.
    The item->parseParameters() is expected to be an object (given in the device description file).

    {"fn": "tuya", "dpid": datapointId, "eval": expression}

    - datapointId: 1-255 the datapoint identifier (DPID) to extract
    - expression: Javascript expression to transform the raw value

    Example: { "parse": {"fn": "tuya", "dpid:" 1, "eval": "Attr.val + R.item('config/offset').val" } }
 */
bool parseTuyaData(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    bool result = false;

    if (ind.clusterId() != TUYA_CLUSTER_ID || !(zclFrame.commandId() == TY_DATA_REPORT || zclFrame.commandId() ==  TY_DATA_RESPONSE || zclFrame.commandId() ==  TY_DATA_STATUS_SEARCH))
    {
        return result;
    }

    if (!item->parseFunction()) // init on first call
    {
        const auto map = parseParameters.toMap();
        if (map.isEmpty())
        {
            return result;
        }

        if (!map.contains(QLatin1String("dpid")) || !map.contains(QLatin1String("eval")))
        {
            return result;
        }

        bool ok = false;
        ZCL_Param param{};
        param.attributes[0] = variantToUint(map.value(QLatin1String("dpid")), 255, &ok);
        if (!ok)
        {
            return result;
        }
        param.valid = 1;
        param.endpoint = ind.srcEndpoint();
        param.clusterIds[0] = ind.clusterId();
        param.clusterCount = 1;
        param.attributeCount = 1;

        item->setParseFunction(parseTuyaData);
        item->setZclProperties(param);
    }

    quint16 seq;
    quint8 dpid;
    quint8 dataType;
    quint16 dataLength;
    quint8 zclDataType = 0;
    const auto &zclParam = item->zclParam();

    QDataStream stream(zclFrame.payload());
    stream.setByteOrder(QDataStream::BigEndian); // tuya is big endian!

    stream >> seq;

    int attrIndex = 0;
    while (!stream.atEnd()) // a message can contain multiple datapoints
    {
        stream >> dpid;
        stream >> dataType;
        stream >> dataLength;

        if (stream.status() != QDataStream::Ok)
        {
            return result;
        }

        deCONZ::NumericUnion num;
        num.u64 = 0;

        switch (dataType)
        {
        case TuyaDataTypeRaw:
        {
            // Not setting value because need to much ressource.
            zclDataType = deCONZ::ZclCharacterString;
        }
        break;
            
        case TuyaDataTypeString:
            return result; // TODO implement?

        case TuyaDataTypeBool:
        { stream >> num.u8; zclDataType = deCONZ::ZclBoolean; }
            break;

        case TuyaDataTypeEnum:
        { stream >> num.u8; zclDataType = deCONZ::Zcl8BitUint; }
            break;

        case TuyaDataTypeValue: // docs aren't clear, assume signed
        {  stream >> num.s32; zclDataType = deCONZ::Zcl32BitInt; }
            break;

        case TuyaDataTypeBitmap:
        {
            switch (dataLength)
            {
            case 1: { stream >> num.u8;  zclDataType = deCONZ::Zcl8BitUint; } break;
            case 2: { stream >> num.u16; zclDataType = deCONZ::Zcl16BitUint; } break;
            case 4: { stream >> num.u32; zclDataType = deCONZ::Zcl32BitUint; } break;
            }
        }
            break;

        default:
            return result; // unkown datatype
        }

        if (dpid == zclParam.attributes[0])
        {
            // map datapoint into ZCL attribute
            deCONZ::ZclAttribute attr(dpid, zclDataType, QLatin1String(""), deCONZ::ZclReadWrite, true);

            if (zclDataType == deCONZ::Zcl32BitInt)
            {
                attr.setValue(qint64(num.s32));
            }
            else
            {
                attr.setValue(quint64(num.u32));
            }

            if (evalZclAttribute(r, item, ind, zclFrame, attrIndex, attr, parseParameters))
            {
                item->setLastZclReport(deCONZ::steadyTimeRef().ref);
                result = true;
            }
        }

        attrIndex++;

        const char *rt = zclFrame.commandId() == TY_DATA_REPORT ? "REPORT" : "RESPONSE";

        DBG_Printf(DBG_INFO, "TY_DATA_%s: seq %u, dpid: 0x%02X, type: 0x%02X, length: %u, val: %d\n",
                   rt, seq, dpid, dataType, dataLength, num.s32);
    }

    return result;
}

/*! A generic function to trigger Tuya device reporting all datapoints.
    Important: This function should be attached to only one item!
    The item->readParameters() is expected to be an object (given in the device description file).

    { "fn": "tuya"}

    Example: { "read": {"fn": "tuya"} }
 */
static DA_ReadResult readTuyaAllData(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &readParameters)
{
    Q_UNUSED(item)
    Q_UNUSED(readParameters);

    DA_ReadResult result{};

    // Workaround: dont't query too quickly, reports will only be send a few seconds after receiving the query command.
    // The device report timer resets on each received query.
    // Not the ideal solution since this is global across all devices but should do the trick for now.
    static deCONZ::SteadyTimeRef lastReadGlobal{};

    auto now = deCONZ::steadyTimeRef();
    if (now - lastReadGlobal < deCONZ::TimeSeconds{15})
    {
        return result;
    }

    lastReadGlobal = now;

    auto *rTop = r->parentResource() ? r->parentResource() : r;

    const auto *extAddr = rTop->item(RAttrExtAddress);
    const auto *nwkAddr = rTop->item(RAttrNwkAddress);

    if (!extAddr || !nwkAddr)
    {
        return result;
    }

    deCONZ::ApsDataRequest req;
    deCONZ::ZclFrame zclFrame;

    req.setDstEndpoint(1); // TODO is this always 1? if not search simple descriptor for Tuya cluster
    req.setTxOptions(deCONZ::ApsTxAcknowledgedTransmission);
    req.setDstAddressMode(deCONZ::ApsNwkAddress);
    req.dstAddress().setNwk(nwkAddr->toNumber());
    req.dstAddress().setExt(extAddr->toNumber());
    req.setClusterId(TUYA_CLUSTER_ID);
    req.setProfileId(HA_PROFILE_ID);
    req.setSrcEndpoint(1); // TODO

    zclFrame.setSequenceNumber(zclNextSequenceNumber());
    zclFrame.setCommandId(TY_DATA_QUERY);

    zclFrame.setFrameControl(deCONZ::ZclFCClusterCommand |
                             deCONZ::ZclFCDirectionClientToServer |
                             deCONZ::ZclFCDisableDefaultResponse);

    // no payload

    { // ZCL frame
        QDataStream stream(&req.asdu(), QIODevice::WriteOnly);
        stream.setByteOrder(QDataStream::LittleEndian);
        zclFrame.writeToStream(stream);
    }

    result.isEnqueued = apsCtrl->apsdeDataRequest(req) == deCONZ::Success;
    result.apsReqId = req.id();
    result.sequenceNumber = zclFrame.sequenceNumber();
    result.clusterId = req.clusterId();

    return result;
}

/*! A generic function to write Tuya data.
    The \p writeParameters is expected to contain one object (given in the device description file).

    { "fn": "tuya", "dpid": datapointId, "dt": dataType, "eval": expression }

    - datapointId: number
    - dataType: string hex value

          bool           0x10
          s32 value      0x2b
          enum           0x30
          8-bit bitmap   0x18
          16-bit bitmap  0x19
          32-bit bitmap  0x1b

    - expression: to transform the item value

    Example: "write": {"fn":"tuya", "dpid": 1,  "dt": "0x10", "eval": "Item.val == 1"}
 */
bool writeTuyaData(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &writeParameters)
{
    Q_ASSERT(r);
    Q_ASSERT(item);
    Q_ASSERT(apsCtrl);

    bool result = false;
    const auto rParent = r->parentResource() ? r->parentResource() : r;
    const auto *extAddr = rParent->item(RAttrExtAddress);
    const auto *nwkAddr = rParent->item(RAttrNwkAddress);

    if (!extAddr || !nwkAddr)
    {
        return result;
    }

    const auto map = writeParameters.toMap();

    if (!map.contains(QLatin1String("dpid")) || !map.contains(QLatin1String("dt")) || !map.contains(QLatin1String("eval")))
    {
        return result;
    }

    bool ok = false;

    const auto dpid = variantToUint(map.value(QLatin1String("dpid")), 255, &ok);
    if (!ok)
    {
        return result;
    }
    const auto dataType = variantToUint(map.value("dt"), UINT8_MAX, &ok);
    switch (dataType)
    {
    case deCONZ::ZclBoolean:
    case deCONZ::Zcl32BitInt:
    case deCONZ::Zcl8BitEnum:
    case deCONZ::Zcl8BitBitMap:
    case deCONZ::Zcl16BitBitMap:
    case deCONZ::Zcl32BitBitMap:
        break;

    default:
        return result; // unsupported datatype
    }

    const auto expr = map.value("eval").toString();

    if (!ok || expr.isEmpty())
    {
        return result;
    }

    DBG_Printf(DBG_INFO, "writeTuyaData, dpid: 0x%02X, type: 0x%02X, expr: %s\n",
               dpid & 0xFF, dataType & 0xFF, qPrintable(expr));

    deCONZ::ApsDataRequest req;
    deCONZ::ZclFrame zclFrame;

    req.setDstEndpoint(1); // TODO is this always 1? if not search simple descriptor for Tuya cluster
    req.setTxOptions(deCONZ::ApsTxAcknowledgedTransmission);
    req.setDstAddressMode(deCONZ::ApsNwkAddress);
    req.dstAddress().setNwk(nwkAddr->toNumber());
    req.dstAddress().setExt(extAddr->toNumber());
    req.setClusterId(TUYA_CLUSTER_ID);
    req.setProfileId(HA_PROFILE_ID);
    req.setSrcEndpoint(1); // TODO

    zclFrame.setSequenceNumber(zclNextSequenceNumber());
    zclFrame.setCommandId(TY_DATA_REQUEST);

    zclFrame.setFrameControl(deCONZ::ZclFCClusterCommand |
                             deCONZ::ZclFCDirectionClientToServer |
                             deCONZ::ZclFCDisableDefaultResponse);


    { // payload
        QVariant value;
        DeviceJs &engine = *DeviceJs::instance();
        engine.reset();
        engine.setResource(r);
        engine.setItem(item);

        if (engine.evaluate(expr) == JsEvalResult::Ok)
        {
            value = engine.result();
            DBG_Printf(DBG_INFO, "Tuya write expression: %s --> %s\n", qPrintable(expr), qPrintable(value.toString()));
        }
        else
        {
            DBG_Printf(DBG_INFO, "failed to evaluate Tuya write expression for %s/%s: %s, err: %s\n", qPrintable(r->item(RAttrUniqueId)->toString()), item->descriptor().suffix, qPrintable(expr), qPrintable(engine.errorString()));
            return result;
        }

        if (!value.isValid())
        {
            return result;
        }

        QDataStream stream(&zclFrame.payload(), QIODevice::WriteOnly);
        stream.setByteOrder(QDataStream::BigEndian); // Tuya is big endian

        stream << quint16(req.id()); // use as sequence number
        stream << quint8(dpid);

        switch (dataType)
        {
        case deCONZ::ZclBoolean:
        {
            stream << quint8(TuyaDataTypeBool);
            stream << quint16(1); // length
            stream << quint8(value.toUInt());
        }
            break;

        case deCONZ::Zcl32BitInt:
        {
            stream << quint8(TuyaDataTypeValue);
            stream << quint16(4); // length
            stream << qint32(value.toInt());
        }
            break;

        case deCONZ::Zcl8BitEnum:
        {
            stream << quint8(TuyaDataTypeEnum);
            stream << quint16(1); // length
            stream << quint8(value.toUInt());
        }
            break;

        case deCONZ::Zcl8BitBitMap:
        {
            stream << quint8(TuyaDataTypeBitmap);
            stream << quint16(1); // length
            stream << quint8(value.toUInt());
        }
            break;

        case deCONZ::Zcl16BitBitMap:
        {
            stream << quint8(TuyaDataTypeBitmap);
            stream << quint16(2); // length
            stream << quint16(value.toUInt());
        }
            break;

        case deCONZ::Zcl32BitBitMap:
        {
            stream << quint8(TuyaDataTypeBitmap);
            stream << quint16(4); // length
            stream << quint32(value.toUInt());
        }
            break;

        default: // TODO unsupported datatype
            return result;
        }
    }

    { // ZCL frame
        QDataStream stream(&req.asdu(), QIODevice::WriteOnly);
        stream.setByteOrder(QDataStream::LittleEndian);
        zclFrame.writeToStream(stream);
    }

    result = apsCtrl->apsdeDataRequest(req) == deCONZ::Success;

    return result;
}

/*! Extracts manufacturer specific Xiaomi ZCL attribute from report commands to basic cluster.

    \param zclFrame - Contains the special report with attribute 0xff01, 0xff02 or 0x00f7.
    \param rtag - The tag or struct index of the attribute to return.
    \returns Parsed attribute, use attr.id() != 0xffff to check for valid result.
 */
deCONZ::ZclAttribute parseXiaomiZclTag(const quint8 rtag, const deCONZ::ZclFrame &zclFrame)
{
    deCONZ::ZclAttribute result;

    quint16 attrId = 0;
    quint8 dataType = 0;
    quint8 length = 0;
    quint16 structElements = 0;

    QDataStream stream(zclFrame.payload());
    stream.setByteOrder(QDataStream::LittleEndian);
    stream.setFloatingPointPrecision(QDataStream::SinglePrecision);

    while (attrId == 0 && !stream.atEnd())
    {
        quint16 a;
        stream >> a;
        stream >> dataType;

        if (dataType == deCONZ::ZclCharacterString || dataType == deCONZ::ZclOctedString)
        {
            stream >> length;
        }

        if (a == 0xff01 && dataType == deCONZ::ZclCharacterString)
        {
            attrId = a;
        }
        else if (a == 0xff02 && dataType == 0x4c /*deCONZ::ZclStruct*/)
        {
            attrId = a;
            stream >> structElements;
        }
        else if (a == 0x00f7 && dataType == deCONZ::ZclOctedString)
        {
            attrId = a;
        }

        if (dataType == deCONZ::ZclCharacterString && attrId != 0xff01)
        {
            for (; length > 0; length--) // skip string attribute
            {
                quint8 dummy;
                stream >> dummy;
            }
        }
    }

    if (stream.atEnd() || attrId == 0)
    {
        return result;
    }

    quint8 tag = 0;

    while (!stream.atEnd())
    {
        if (attrId == 0xff01 || attrId == 0x00f7)
        {
            stream >> tag;
        }

        stream >> dataType;

        deCONZ::ZclAttribute atmp(tag, dataType, QLatin1String(""), deCONZ::ZclRead, true);

        if (!atmp.readFromStream(stream))
        {
            return result;
        }

        if (tag == rtag)
        {
            result = atmp;
            break;
        }

        if (structElements > 0)
        {
            tag++; // running struct index
        }
    }

    return result;
}

/*! A generic function to parse ZCL values from Xiaomi special report commands.
    The item->parseParameters() is expected to be an object (given in the device description file).

    {"fn": "xiaomi:special", "ep": endpoint, "at": attributeId, "idx": index, "eval": expression}

    - endpoint: (optional), 0xff means any endpoint (default: 0xff)
    - attributeId: string hex value of 0xff01, 0xff02 or 0x00f7.
    - index: string hex value representing the tag or index in the structure
    - expression: Javascript expression to transform the raw value (as alternative "script" can be used to reference a external JS script file)

    Example: { "parse": {"fn": "xiaomi:special", "at": "0xff01", "idx": "0x01", "eval": "Item.val = Attr.val" } }
 */
bool parseXiaomiSpecial(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    bool result = false;

    if (zclFrame.commandId() != deCONZ::ZclReportAttributesId)
    {
        return result;
    }

    if (ind.clusterId() != 0x0000 && ind.clusterId() != 0xfcc0) // must be basic or lumi specific cluster
    {
        return result;
    }

    if (!item->parseFunction()) // init on first call
    {
        Q_ASSERT(!parseParameters.isNull());
        if (parseParameters.isNull())
        {
            return result;
        }

        const auto map = parseParameters.toMap();

        bool ok = true;
        ZCL_Param param;

        param.endpoint = BroadcastEndpoint; // default
        param.clusterIds[0] = 0x0000;
        param.clusterCount = 1;
        
        if (ind.clusterId() == 0xfcc0)
        {
            param.clusterIds[0] = 0xfcc0;
            param.clusterCount = 1;
            param.manufacturerCode = 0x115f;
        }

        if (map.contains(QLatin1String("ep")))
        {
            param.endpoint = variantToUint(map["ep"], UINT8_MAX, &ok);
        }
        const auto at = ok ? variantToUint(map["at"], UINT16_MAX, &ok) : 0;
        const auto idx = ok ? variantToUint(map["idx"], UINT16_MAX, &ok) : 0;

        DBG_Assert(at == 0xff01 || at == 0xff02 || at == 0x00f7);
        if (!ok)
        {
            return result;
        }

        param.attributeCount = 2;
        param.attributes[0] = at;
        // keep tag/idx as second "attribute id"
        param.attributes[1] = idx;

        if (param.endpoint == AutoEndpoint)
        {
            param.endpoint = resolveAutoEndpoint(r);

            if (param.endpoint == AutoEndpoint)
            {
                return result;
            }
        }

        item->setParseFunction(parseXiaomiSpecial);
        item->setZclProperties(param);
    }

    const auto &zclParam = item->zclParam();

    if (!(ind.clusterId() == 0x0000 || ind.clusterId() == 0xfcc0) || zclFrame.payload().isEmpty())
    {
        return result;
    }

    if (zclParam.endpoint < BroadcastEndpoint && zclParam.endpoint != ind.srcEndpoint())
    {
        return result;
    }

    Q_ASSERT(zclParam.attributeCount == 2); // attribute id + tag/idx
    const auto attr = parseXiaomiZclTag(zclParam.attributes[1], zclFrame);

    int attrIndex = 0;
    if (evalZclAttribute(r, item, ind, zclFrame, attrIndex, attr, parseParameters))
    {
        result = true;
    }

    return result;
}

/*! A function to parse IAS Zone status change notifications or read/report commands for IAS Zone status of the IAS Zone cluster.
    The item->parseParameters() is expected to be an object (given in the device description file).

    {"fn": "ias:zonestatus", "mask": expression}

    - mask (optional): The bitmask to be applied for Alarm1 and Alarm2 of the IAS zone status value as list of strings

    Example: { "parse": {"fn": "ias:zonestatus", "mask": "alarm1,alarm2" } }
 */
bool parseIasZoneNotificationAndStatus(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    bool result = false;

    if (ind.clusterId() != IAS_ZONE_CLUSTER_ID)
    {
        return result;
    }

    if (ind.srcEndpoint() != resolveAutoEndpoint(r))
    {
        return result;
    }

    if (zclFrame.isClusterCommand())  // is IAS Zone status notification?
    {
        if (zclFrame.commandId() != CMD_STATUS_CHANGE_NOTIFICATION)
        {
            return result;
        }

    }
    else if (zclFrame.commandId() != deCONZ::ZclReadAttributesResponseId && zclFrame.commandId() != deCONZ::ZclReportAttributesId) // is read or report?
    {
        return result;
    }

    if (!item->parseFunction()) // init on first call
    {
        item->setParseFunction(parseIasZoneNotificationAndStatus);
    }

    QDataStream stream(zclFrame.payload());
    stream.setByteOrder(QDataStream::LittleEndian);

    quint16 zoneStatus = UINT16_MAX;

    while (!stream.atEnd())
    {
        if (zclFrame.isClusterCommand())
        {
            quint8 extendedStatus;
            quint8 zoneId;
            quint16 delay;

            stream >> zoneStatus;
            stream >> extendedStatus; // reserved, set to 0
            stream >> zoneId;
            stream >> delay;

            DBG_Assert(stream.status() == QDataStream::Ok);
        }
        else
        {
            quint16 attrId;
            quint8 status;
            quint8 dataType;

            stream >> attrId;

            if (zclFrame.commandId() == deCONZ::ZclReadAttributesResponseId)
            {
                stream >> status;
                if (status != deCONZ::ZclSuccessStatus)
                {
                    continue;
                }
            }

            stream >> dataType;
            deCONZ::ZclAttribute attr(attrId, dataType, QLatin1String(""), deCONZ::ZclReadWrite, true);

            if (!attr.readFromStream(stream))
            {
                break;
            }

            if (attr.id() == 0x0002)
            {
                zoneStatus = attr.numericValue().u16;
                break;
            }
        }
    }

    if (zoneStatus != UINT16_MAX)
    {
        int mask = 0;
        const char *suffix = item->descriptor().suffix;

        if (suffix == RStateAlarm || suffix == RStateCarbonMonoxide || suffix == RStateFire || suffix == RStateOpen ||
            suffix == RStatePresence || suffix == RStateVibration || suffix == RStateWater)
        {
            const auto map = parseParameters.toMap();

            if (map.contains(QLatin1String("mask")))
            {
                QStringList alarmMask = map["mask"].toString().split(',', SKIP_EMPTY_PARTS);

                if (alarmMask.contains(QLatin1String("alarm1"))) { mask |= STATUS_ALARM1; }
                if (alarmMask.contains(QLatin1String("alarm2"))) { mask |= STATUS_ALARM2; }
            }
        }
        else if (suffix == RStateTampered)
        {
            mask |= STATUS_TAMPER;
        }
        else if (suffix == RStateLowBattery)
        {
            mask |= STATUS_BATTERY;
        }
        else if (suffix == RStateTest)
        {
            mask |= STATUS_TEST;
        }

        item->setValue((zoneStatus & mask) != 0);
        item->setLastZclReport(deCONZ::steadyTimeRef().ref);    // Treat as report

        DeviceJS_ResourceItemValueChanged(item); // since this isn't going through JS add item to the changed set here
        result = true;
    }

    return result;
}

/*! A function to write current time data to the time server cluster, syncing on-device RTC. Time calculations are borrowed from time.cpp.

    {"fn": "time"}

    - The function does not require any further parameters

    Example: { "write": {"fn": "time"} }
 */
bool writeTimeData(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &writeParameters)
{
    Q_UNUSED(writeParameters);
    Q_UNUSED(item);

    Q_ASSERT(r);
    Q_ASSERT(apsCtrl);

    bool result = false;
    const auto rParent = r->parentResource() ? r->parentResource() : r;
    const auto *extAddr = rParent->item(RAttrExtAddress);
    const auto *nwkAddr = rParent->item(RAttrNwkAddress);

    if (!extAddr || !nwkAddr)
    {
        return result;
    }

    quint8 endpoint = resolveAutoEndpoint(r);

    if (endpoint == AutoEndpoint)
    {
        return result;
    }
    
    DBG_Printf(DBG_DDF, "%s correcting time drift...\n", r->item(RAttrUniqueId)->toCString());

    const QDateTime now = QDateTime::currentDateTimeUtc();
    const QDateTime yearStart(QDate(QDate::currentDate().year(), 1, 1), QTime(0, 0), Qt::UTC);
    const QTimeZone timeZone(QTimeZone::systemTimeZoneId());

    QDateTime epoch;

    quint32 time_now = 0xFFFFFFFF;              // id 0x0000 Time
    qint8 time_status = 0x0D;                   // id 0x0001 TimeStatus Master|MasterZoneDst|Superseding
    qint32 time_zone = 0xFFFFFFFF;              // id 0x0002 TimeZone
    quint32 time_dst_start = 0xFFFFFFFF;        // id 0x0003 DstStart
    quint32 time_dst_end = 0xFFFFFFFF;          // id 0x0004 DstEnd
    qint32 time_dst_shift = 0xFFFFFFFF;         // id 0x0005 DstShift
    quint32 time_valid_until_time = 0xFFFFFFFF; // id 0x0009 ValidUntilTime

    epoch = QDateTime(QDate(2000, 1, 1), QTime(0, 0), Qt::UTC);;
    time_now = epoch.secsTo(now);
    time_zone = timeZone.offsetFromUtc(yearStart);

    if (timeZone.hasTransitions())
    {
        const QTimeZone::OffsetData dstStartOffsetData = timeZone.nextTransition(yearStart);
        const QTimeZone::OffsetData dstEndOffsetData = timeZone.nextTransition(dstStartOffsetData.atUtc);
        time_dst_start = epoch.secsTo(dstStartOffsetData.atUtc);
        time_dst_end = epoch.secsTo(dstEndOffsetData.atUtc);
        time_dst_shift = dstStartOffsetData.daylightTimeOffset;
    }

    time_valid_until_time = time_now + (3600 * 24);

    deCONZ::ApsDataRequest req;
    deCONZ::ZclFrame zclFrame;

    req.setDstEndpoint(endpoint);
    req.setTxOptions(deCONZ::ApsTxAcknowledgedTransmission);
    req.setDstAddressMode(deCONZ::ApsExtAddress);
    req.dstAddress().setNwk(nwkAddr->toNumber());
    req.dstAddress().setExt(extAddr->toNumber());
    req.setClusterId(TIME_CLUSTER_ID);
    req.setProfileId(HA_PROFILE_ID);
    req.setSrcEndpoint(1); // TODO

    zclFrame.setSequenceNumber(zclNextSequenceNumber());
    zclFrame.setCommandId(deCONZ::ZclWriteAttributesId);

    zclFrame.setFrameControl(deCONZ::ZclFCProfileCommand |
                             deCONZ::ZclFCDirectionClientToServer |
                             deCONZ::ZclFCDisableDefaultResponse);

    { // payload
        QDataStream stream(&zclFrame.payload(), QIODevice::WriteOnly);
        stream.setByteOrder(QDataStream::LittleEndian);

        stream << (quint16) 0x0000; // Time
        stream << (quint8) deCONZ::ZclUtcTime;
        stream << time_now;

        stream << (quint16) 0x0001; // Time Status
        stream << (quint8) deCONZ::Zcl8BitBitMap;
        stream << time_status;

        stream << (quint16) 0x0002; // Time Zone
        stream << (quint8) deCONZ::Zcl32BitInt;
        stream << time_zone;

        stream << (quint16) 0x0003; // Dst Start
        stream << (quint8) deCONZ::Zcl32BitUint;
        stream << time_dst_start;

        stream << (quint16) 0x0004; // Dst End
        stream << (quint8) deCONZ::Zcl32BitUint;
        stream << time_dst_end;

        stream << (quint16) 0x0005; // Dst Shift
        stream << (quint8) deCONZ::Zcl32BitInt;
        stream << time_dst_shift;

        stream << (quint16) 0x0009; // Valid Until Time
        stream << (quint8) deCONZ::ZclUtcTime;
        stream << time_valid_until_time;
    }

    { // ZCL frame
        QDataStream stream(&req.asdu(), QIODevice::WriteOnly);
        stream.setByteOrder(QDataStream::LittleEndian);
        zclFrame.writeToStream(stream);
    }

    result = apsCtrl->apsdeDataRequest(req) == deCONZ::Success;

    return result;
}

/*! A specialized function to parse time (utc), local and last set time from read/report commands of the time cluster and auto-sync time if needed.
    The item->parseParameters() is expected to be an object (given in the device description file).

    {"fn": "time"}

    - The function does not require any further parameters

    Example: { "parse": {"fn": "time"} }
 */
bool parseAndSyncTime(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    Q_UNUSED(parseParameters);
    bool result = false;

    if (ind.clusterId() != TIME_CLUSTER_ID)
    {
        return result;
    }

    if (ind.srcEndpoint() != resolveAutoEndpoint(r))
    {
        return result;
    }

    if (zclFrame.commandId() != deCONZ::ZclReadAttributesResponseId && zclFrame.commandId() != deCONZ::ZclReportAttributesId) // is read or report?
    {
        return result;
    }

    if (!item->parseFunction()) // init on first call
    {
        item->setParseFunction(parseAndSyncTime);
    }

    QDataStream stream(zclFrame.payload());
    stream.setByteOrder(QDataStream::LittleEndian);

    const QDateTime epoch = QDateTime(QDate(2000, 1, 1), QTime(0, 0), Qt::UTC);
    const char *suffix = item->descriptor().suffix;

    while (!stream.atEnd())
    {
        quint16 attrId;
        quint8 status;
        quint8 dataType;

        stream >> attrId;

        if (zclFrame.commandId() == deCONZ::ZclReadAttributesResponseId)
        {
            stream >> status;
            if (status != deCONZ::ZclSuccessStatus)
            {
                continue;
            }
        }

        stream >> dataType;
        deCONZ::ZclAttribute attr(attrId, dataType, QLatin1String(""), deCONZ::ZclReadWrite, true);

        if (!attr.readFromStream(stream))
        {
            break;
        }

        switch (attrId) {
        case TIME_ATTRID_TIME:
        {
            if (suffix == RStateUtc)
            {
                QDateTime time = epoch.addSecs(attr.numericValue().u32);
                const qint32 drift = QDateTime::currentDateTimeUtc().secsTo(time);

                if (item->toVariant().toDateTime().toMSecsSinceEpoch() != time.toMSecsSinceEpoch())
                {
                    item->setValue(time, ResourceItem::SourceDevice);
                }

                if (drift < -10 || drift > 10)
                {
                    DBG_Printf(DBG_DDF, "%s/%s : time drift detected, %d seconds to now\n", r->item(RAttrUniqueId)->toCString(), suffix, drift);

                    auto *apsCtrl = deCONZ::ApsController::instance();

                    if (writeTimeData(r, item, apsCtrl, item->toVariant())) // last parameter's content is irrelevant
                    {
                        // Check if drift got eliminated
                        const auto &ddfItem = DDF_GetItem(item);
                        const auto readFunction = DA_GetReadFunction(ddfItem.readParameters);
                        auto res = readFunction(r, item, apsCtrl, ddfItem.readParameters);

                        if (res.isEnqueued)
                        {
                            DBG_Printf(DBG_DDF, "%s time verification queued...\n", r->item(RAttrUniqueId)->toCString());
                        }
                    }
                }
                else
                {
                    DBG_Printf(DBG_DDF, "%s/%s : NO considerable time drift detected, %d seconds to now\n", r->item(RAttrUniqueId)->toCString(), suffix, drift);
                }

                item->setLastZclReport(deCONZ::steadyTimeRef().ref);    // Treat as report

                result = true;
            }
        }
            break;

        case TIME_ATTRID_LOCAL_TIME:
        {
            if (suffix == RStateLocaltime)
            {
                QDateTime time = epoch.addSecs(attr.numericValue().u32 - QDateTime::currentDateTime().offsetFromUtc());

                if (item->toVariant().toDateTime().toMSecsSinceEpoch() != time.toMSecsSinceEpoch())
                {
                    item->setValue(time, ResourceItem::SourceDevice);
                }

                item->setLastZclReport(deCONZ::steadyTimeRef().ref);     // Treat as report

                result = true;
            }
        }
            break;

        case TIME_ATTRID_LAST_SET_TIME:
        {
            if (suffix == RStateLastSet)
            {
                QDateTime time = epoch.addSecs(attr.numericValue().u32);

                if (item->toVariant().toDateTime().toMSecsSinceEpoch() != time.toMSecsSinceEpoch())
                {
                    item->setValue(time, ResourceItem::SourceDevice);
                }

                item->setLastZclReport(deCONZ::steadyTimeRef().ref);     // Treat as report

                result = true;
            }
        }
            break;
        }
    }

    if (result)
    {
        DeviceJS_ResourceItemValueChanged(item);
    }

    return result;
}

/*! A generic function to read ZCL attributes.
    The item->readParameters() is expected to be an object (given in the device description file).

    { "fn": "zcl:attr", "ep": endpoint, "cl" : clusterId, "mf": manufacturerCode, "at": attributeId, "noseq": noSequenceNumber  }

    - endpoint: the destination endpoint, use 0 for auto endpoint (from the uniqueid)
    - clusterId: string hex value
    - manufacturerCode: (optional) string hex value
    - attributeId: string hex value or array of up to 8 string hex values
    - noSequenceNumber: (optional) bool must be set to `true` and must only be present if needed

    Example: { "read": {"fn": "zcl:attr", "ep": 1, "cl": "0x0402", "mf": "0x110b", "at": "0x0000"} }
 */
static DA_ReadResult readZclAttribute(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &readParameters)
{
    Q_UNUSED(item)

    DA_ReadResult result{};

    Q_ASSERT(!readParameters.isNull());
    if (readParameters.isNull())
    {
        return result;
    }

    auto *rTop = r->parentResource() ? r->parentResource() : r;

    const auto *extAddr = rTop->item(RAttrExtAddress);
    const auto *nwkAddr = rTop->item(RAttrNwkAddress);

    if (!extAddr || !nwkAddr)
    {
        return result;
    }

    auto param = getZclParam(readParameters.toMap());

    if (!param.valid)
    {
        return result;
    }

    if (param.endpoint == AutoEndpoint)
    {
        param.endpoint = resolveAutoEndpoint(r);
        param.endpoint = DEV_ResolveDestinationEndpoint(extAddr->toNumber(), param.endpoint, param.clusterIds[0], param.frameControl);

        if (param.endpoint == AutoEndpoint)
        {
            return result;
        }
    }

    const auto zclResult = ZCL_ReadAttributes(param, extAddr->toNumber(), nwkAddr->toNumber(), apsCtrl);

    result.isEnqueued = zclResult.isEnqueued;
    result.apsReqId = zclResult.apsReqId;
    result.sequenceNumber = zclResult.sequenceNumber;
    result.clusterId = param.clusterIds[0];
    result.ignoreResponseSequenceNumber = param.ignoreResponseSeq == 1;

    return result;
}

/*! A generic function to write ZCL attributes.
    The \p writeParameters is expected to contain one object (given in the device description file).

    { "fn": "zcl:attr", "ep": endpoint, "cl": clusterId, "mf": manufacturerCode, "at": attributeId, "dt": zclDataType, "eval": expression }

    - endpoint: the destination endpoint, use 0 for auto endpoint (from the uniqueid)
    - clusterId: string hex value
    - manufacturerCode: (optional) string hex value
    - attributeId: string hex value
    - zclDataType: string hex value
    - expression: to transform the item value to the attribute value

    Example: "write": {"fn": "zcl:attr", "cl": "0x0000", "mf": "0x11F5", "at": "0xff0d",  "dt": "0x20", "eval": "Item.val"}
 */
bool writeZclAttribute(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &writeParameters)
{
    Q_ASSERT(r);
    Q_ASSERT(item);
    Q_ASSERT(apsCtrl);

    bool result = false;

    const auto rParent = r->parentResource() ? r->parentResource() : r;
    const auto *extAddr = rParent->item(RAttrExtAddress);
    const auto *nwkAddr = rParent->item(RAttrNwkAddress);

    if (!extAddr || !nwkAddr)
    {
        return result;
    }

    const auto map = writeParameters.toMap();
    ZCL_Param param = getZclParam(map);

    if (!param.valid)
    {
        return result;
    }

    if (param.attributeCount != 1)
    {
        return result;
    }

    if (param.endpoint == AutoEndpoint)
    {
        param.endpoint = resolveAutoEndpoint(r);
        param.endpoint = DEV_ResolveDestinationEndpoint(extAddr->toNumber(), param.endpoint, param.clusterIds[0], param.frameControl);

        if (param.endpoint == AutoEndpoint)
        {
            return result;
        }
    }

    if (!map.contains("dt") || !map.contains("eval"))
    {
        return result;
    }

    bool ok;
    const auto dataType = variantToUint(map.value("dt"), UINT8_MAX, &ok);
    const auto expr = map.value("eval").toString();
    if (!ok || expr.isEmpty())
    {
        return result;
    }
    deCONZ::ZclAttribute attribute(param.attributes[0], dataType, QLatin1String(""), deCONZ::ZclReadWrite, true);

    DeviceJs &engine = *DeviceJs::instance();
    engine.reset();
    engine.setResource(r);
    engine.setItem(item);
    if (engine.evaluate(expr) == JsEvalResult::Ok)
    {
        const auto value = engine.result();
        DBG_Printf(DBG_DDF, "%s/%s expression: %s --> %s\n", r->item(RAttrUniqueId)->toCString(), item->descriptor().suffix, qPrintable(expr), qPrintable(value.toString()));
        attribute.setValue(value);
    }
    else
    {
        DBG_Printf(DBG_DDF, "failed to evaluate expression for %s/%s: %s, err: %s\n", qPrintable(r->item(RAttrUniqueId)->toString()), item->descriptor().suffix, qPrintable(expr), qPrintable(engine.errorString()));
        return result;
    }

    const auto zclResult = ZCL_WriteAttribute(param, extAddr->toNumber(), nwkAddr->toNumber(), apsCtrl, &attribute);

    result = zclResult.isEnqueued;
    return result;
}

/*! A generic function to send a cluster-specific ZCL command.
    The \p cmdParameters is expected to contain one object (given in the device description file).

    { "fn": "zcl:cmd", "ep": endpoint, "cl": clusterId, "mf": manufacturerCode, "cmd": commandId, "fc": frameControl, "eval": expression }

    - endpoint: the destination endpoint, use 0 for auto endpoint (from the uniqueid)
    - clusterId: string hex value
    - manufacturerCode: (optional) string hex value
    - commandId: string hex value
    - frameControl: (optional) string hex value, OR combined 8-bit bitmap to overwrite ZCL frame control

          ZclFCProfileCommand          = 0x00,
          ZclFCClusterCommand          = 0x01,
          ZclFCManufacturerSpecific    = 0x04,
          ZclFCDirectionServerToClient = 0x08,
          ZclFCDirectionClientToServer = 0x00,
          ZclFCEnableDefaultResponse   = 0x00,
          ZclFCDisableDefaultResponse  = 0x10

    - expression: (optional) to transform the item value to the command payload as hex string value

    Example: "read": {"fn": "zcl:cmd", "ep": "0x0b", "cl": "0x0000", "mf": "0x100b", "cmd": "0xc0", "eval": "'002d00000040'"}

    \param ackRequest - true to request APS acknowledged transmission, false to send unacknowledged
 */
static DA_ReadResult sendZclCommand(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &cmdParameters,
                                    bool ackRequest)
{
    Q_ASSERT(r);
    Q_ASSERT(item);
    Q_ASSERT(apsCtrl);

    DA_ReadResult result{};

    const auto rParent = r->parentResource() ? r->parentResource() : r;
    const auto *extAddr = rParent->item(RAttrExtAddress);
    const auto *nwkAddr = rParent->item(RAttrNwkAddress);

    if (!extAddr || !nwkAddr)
    {
        return result;
    }

    const auto map = cmdParameters.toMap();
    ZCL_Param param = getZclParam(map);

    if (!param.valid)
    {
        return result;
    }

    std::vector<uint8_t> payload;

    if (map.contains("eval"))
    {
        const auto expr = map.value("eval").toString();
        if (expr.isEmpty())
        {
            return result;
        }
        DeviceJs &engine = *DeviceJs::instance();
        engine.reset();
        engine.setResource(r);
        engine.setItem(item);
        if (engine.evaluate(expr) == JsEvalResult::Ok)
        {
            const auto value = engine.result();
            DBG_Printf(DBG_DDF, "%s/%s expression: %s --> %s\n", r->item(RAttrUniqueId)->toCString(), item->descriptor().suffix, qPrintable(expr), qPrintable(value.toString()));
            auto a = QByteArray::fromHex(value.toString().toLatin1());
            for (const auto b : a)
            {
                payload.push_back(b);
            }
        }
        else
        {
            DBG_Printf(DBG_DDF, "failed to evaluate expression for %s/%s: %s, err: %s\n", qPrintable(r->item(RAttrUniqueId)->toString()), item->descriptor().suffix, qPrintable(expr), qPrintable(engine.errorString()));
            return result;
        }
    }

    if (param.endpoint == BroadcastEndpoint || param.endpoint == AutoEndpoint)
    {
        param.endpoint = resolveAutoEndpoint(r);
        param.endpoint = DEV_ResolveDestinationEndpoint(extAddr->toNumber(), param.endpoint, param.clusterIds[0], param.frameControl);

        if (param.endpoint == BroadcastEndpoint || param.endpoint == AutoEndpoint)
        {
            return result;
        }
    }

    const auto zclResult = ZCL_SendCommand(param, extAddr->toNumber(), nwkAddr->toNumber(), apsCtrl, &payload, ackRequest);

    result.isEnqueued = zclResult.isEnqueued;
    result.apsReqId = zclResult.apsReqId;
    result.sequenceNumber = zclResult.sequenceNumber;
    result.clusterId = param.clusterIds[0];
    result.ignoreResponseSequenceNumber = param.ignoreResponseSeq == 1;

    return result;
}

/*! Overload to send a cluster-specific ZCL command without APS acknowledged transmission.

    This is the variant used as ReadFunction_t and by DDF related functions.

    Note: don't give \p ackRequest of the function above a default value, a default argument
    together with this overload makes calls with four arguments ambiguous.
 */
static DA_ReadResult sendZclCommand(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &cmdParameters)
{
    return sendZclCommand(r, item, apsCtrl, cmdParameters, false);
}

/*! A generic function to send a cluster-specific ZCL command.
    The \p cmdParameters is expected to contain one object (given in the device description file).

    { "fn": "zcl:cmd", "ep": endpoint, "cl": clusterId, "mf": manufacturerCode, "cmd": commandId, "eval": expression }

    - endpoint: the destination endpoint, use 0 for auto endpoint (from the uniqueid)
    - clusterId: string hex value
    - manufacturerCode: (optional) string hex value
    - commandId: string hex value
    - expression: (optional) to transform the item value to the command payload as hex string value

    Example: "write": {"fn": "zcl:cmd", "cl": "0x0000", "mf": "0x100b", "cmd": "0xc0",  "eval": "'002d00000040'"}
 */
bool writeZclCommand(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &cmdParameters)
{
    const auto result = sendZclCommand(r, item, apsCtrl, cmdParameters);
    return result.isEnqueued;
}

/*! A minimal parse function that filters only by cluster ID and delegates all
    ZCL parsing to the JavaScript handler.

    {"fn": "zcl:cluster", "cl": "0xFC00", "eval": "..."}
    {"fn": "zcl:cluster", "cl": ["0xFC00", "0xFC01"], "script": "handler.js"}

    Available JS globals: ZclFrame (cmd, payloadSize, isClCmd, at), SrcEp, ClusterId, R, Item
 */
bool parseZclCluster(Resource *r, ResourceItem *item, const deCONZ::ApsDataIndication &ind, const deCONZ::ZclFrame &zclFrame, const QVariant &parseParameters)
{
    bool result = false;

    if (!item->parseFunction())
    {
        const auto map = parseParameters.toMap();
        const auto cl = map["cl"];

        ZCL_Param param{};
        param.valid = 1;

        if (cl.type() == QVariant::List)
        {
            for (const auto &c : cl.toList())
            {
                if (param.clusterCount >= ZCL_Param::MaxClusters)
                    break;
                bool ok = false;
                const uint16_t val = variantToUint(c, UINT16_MAX, &ok);
                if (ok)
                {
                    param.clusterIds[param.clusterCount++] = val;
                }
            }
        }
        else
        {
            bool ok = false;
            const uint16_t val = variantToUint(cl, UINT16_MAX, &ok);
            if (ok)
            {
                param.clusterIds[0] = val;
                param.clusterCount = 1;
            }
        }

        if (param.clusterCount == 0)
            return result;

        param.endpoint = BroadcastEndpoint;
        if (map.contains("ep"))
        {
            bool ok = false;
            const auto ep = variantToUint(map["ep"], UINT8_MAX, &ok);
            if (ok)
                param.endpoint = ep;
        }

        item->setParseFunction(parseZclCluster);
        item->setZclProperties(param);
    }

    const auto &zp = item->zclParam();

    if (zp.endpoint < BroadcastEndpoint && zp.endpoint != ind.srcEndpoint())
    {
        return result;
    }

    bool clusterMatch = (ind.clusterId() == zp.clusterIds[0]);
    if (!clusterMatch && zp.clusterCount > 0)
    {
        for (size_t i = 0; i < zp.clusterCount && i < ZCL_Param::MaxClusters; i++)
        {
            if (ind.clusterId() == zp.clusterIds[i])
            {
                clusterMatch = true;
                break;
            }
        }
    }

    if (!clusterMatch)
        return result;

    if (evalZclFrame(r, item, ind, zclFrame, parseParameters))
        result = true;

    return result;
}




bool writeCoverCommand(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &cmdParameters)
{
	auto map = cmdParameters.toMap();
	QString command = map[QLatin1String("cmd")].toString();

	DBG_Printf(DBG_INFO, "CVR_before: COMMAND: %s\n", qPrintable(command));

	if (!command.isEmpty())
	{
		if (item->toBool() && command != "0x00")
		{
			map[QLatin1String("cmd")] = "0x00";
		}
		else if (!item->toBool() && command != "0x01")
		{
			map[QLatin1String("cmd")] = "0x01";
		}
	}
	
	DBG_Printf(DBG_INFO, "CVR_after: COMMAND: %s\n", qPrintable(map[QLatin1String("cmd")].toString()));
	
	const auto result = sendZclCommand(r, item, apsCtrl, QVariant::fromValue(map));
    return result.isEnqueued;
}






/*
    ubisys J1 / J1-R window covering calibration

    http://www.ubisys.de/downloads/ubisys-j1-technical-reference.pdf
    page 18, chapter 7.2.5.1. Calibration

    Step 1
       In order to calibrate the device, first choose the appropriate device type.
       0 = Roller Shade Lift only, ..., 6 = Shutter Tilt only, ..., 8 Tilt Blind Lift & Tilt
       Write attribute 0x10F2:0x0000 ("WindowCoveringType") accordingly.
    Step 2
       Prepare calibration by setting these values:
       Write attribute 0x10F2:0x0010 ("InstalledOpenLimitLift") as 0x0000 = 0cm.
       Write attribute 0x10F2:0x0011 ("InstalledClosedLimitLift") as 0x00F0 = 240cm.
       Write attribute 0x10F2:0x0012 ("InstalledOpenLimitTilt") as 0x0000 = 0°.
       Write attribute 0x10F2:0x0013 ("InstalledClosedLimitTilt") as 0x0384 = 90.0°.
       Write attribute 0x10F2:0x1001 ("LiftToTiltTransitionSteps") as 0xFFFF = invalid.
       Write attribute 0x10F2:0x1002 ("TotalSteps") as 0xFFFF = invalid.
       Write attribute 0x10F2:0x1003 ("LiftToTiltTransitionSteps2") as 0xFFFF = invalid.
       Write attribute 0x10F2:0x1004 ("TotalSteps2") as 0xFFFF = invalid
    Step 3
       Enter calibration mode:
       Write attribute 0x0017 ("Mode") as 0x02.
    Step 4
       Send the "move down" command and "stop" after a few centimeters.
    Step 5
       Send the "move up" command. When the device reaches its top position,
       J1 will recognize the upper bound.
    Step 6
       After J1 has reached the top position and the motor has stopped, send the "move down" command.
    Step 7
       After J1 has reached the lower bound and the motor has stopped, send the "move up" command.
       J1 will search for the upper bound. Once the top position is reached,
       calibration of the total steps in both directions is complete.
    Step 8
       In case of a tilt blind set attribute 0x10F2:0x1001 and 0x10F2:0x1003 to the time it takes for a lift-to tilt
       transition (down) or a tilt-to-lift transition (up), respectively. Otherwise proceed with the next step.
    Step 9
       To leave calibration mode, clear bit #1 in the Mode attribute, e.g. write attribute 0x0017 as 0x00.

    Implementation notes

    - Step 1 and 2 are sent as one manufacturer specific write attributes command (J1StepPrepare).
    - Step 4 sends no "stop", "move up" 2 seconds after "move down" reverses the motor (as the legacy code did).
    - Step 8 (tilt transition steps) is not handled, these can be set via config/ubisys_j1_lifttotilttransitionsteps(2).
    - All frames are sent via sendZclCommand() with crafted parameters and APS acknowledged transmission, so that
      lost frames are retried by the stack. A frame which can't be delivered at all still advances the step, a lost
      preparation frame results in a failed verification of config/windowcoveringtype and a StateChange timeout.
    - A step is only carried out when no APS request of the device is unconfirmed, so that a retransmission
      can't arrive after the command of the following step.
    - Motor stop is detected via the state/operationalstatus item which must be on the same sub-device
      as config/windowcoveringtype, so that its attribute reports tick the StateChange.
 */
#define UBISYS_J1_MFR_CODE                "0x10F2"
#define UBISYS_J1_CMD_WRITE_ATTRIBUTES    "0x02"
#define UBISYS_J1_CMD_MOVE_UP             "0x00"
#define UBISYS_J1_CMD_MOVE_DOWN           "0x01"
#define UBISYS_J1_FC_WRITE                "0x10" // profile wide, client to server, disable default response
#define UBISYS_J1_FC_WRITE_MFR            "0x14" // as above + manufacturer specific
#define UBISYS_J1_TABLE_SIZE              4
#define UBISYS_J1_CTX_STALE_MS            (15 * 60 * 1000) // well above the DDF change.timeout
#define UBISYS_J1_MOTOR_MIN_MS            4000             // time for the motor to start and report
#define UBISYS_J1_NO_REPORT_FALLBACK_MS   30000            // legacy timing if no OperationalStatus report arrives
#define UBISYS_J1_DEFAULT_CHANGE_TIMEOUT  180              // seconds, StateChange default

enum J1CalibrationStep : uint8_t
{
    J1StepCleanup = 0,          //! Mode = 0x00, clears calibration mode of an aborted run
    J1StepPrepare = 1,          //! type + limits (manufacturer specific)
    J1StepEnterCalibration = 2, //! Mode = 0x02
    J1StepMoveDown = 3,         //! move down a bit
    J1StepMoveUp = 4,           //! reverse, search upper bound
    J1StepSearchLowerBound = 5, //! motor stopped at top, move down
    J1StepSearchUpperBound = 6, //! motor stopped at bottom, move up
    J1StepLeaveCalibration = 7, //! motor stopped at top, Mode = 0x00
    J1StepDone = 8              //! waits until the StateChange has verified or timed out
};

struct UbisysJ1CalibrationCtx
{
    uint64_t extAddr = 0; //! 0 = free entry
    uint8_t step = J1StepCleanup;
    uint8_t coveringType = 0;
    deCONZ::SteadyTimeRef stepStart; //! for elapsed time checks
    QDateTime stepStartWall; //! compared with ResourceItem::lastSet()
};

static std::array<UbisysJ1CalibrationCtx, UBISYS_J1_TABLE_SIZE> _DA_J1CalibrationTable;

/*! Moves \p ctx to \p step and restarts the step timers. */
static void J1SetStep(UbisysJ1CalibrationCtx *ctx, uint8_t step)
{
    DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step %u --> %u\n", (unsigned long long)ctx->extAddr, ctx->step, step);

    ctx->step = step;
    ctx->stepStart = deCONZ::steadyTimeRef();
    ctx->stepStartWall = QDateTime::currentDateTime();
}

/*! Starts a new calibration run in \p ctx for \p extAddr. */
static void J1StartContext(UbisysJ1CalibrationCtx *ctx, uint64_t extAddr)
{
    *ctx = {};
    ctx->extAddr = extAddr;
    J1SetStep(ctx, J1StepCleanup);
}

/*! Returns the calibration context of \p extAddr, a new one is started if none exists.

    Entries which didn't progress for UBISYS_J1_CTX_STALE_MS belong to a failed StateChange
    and are restarted or reused.

    \returns nullptr if the table is full.
 */
static UbisysJ1CalibrationCtx *J1GetContext(uint64_t extAddr)
{
    const auto now = deCONZ::steadyTimeRef();
    UbisysJ1CalibrationCtx *freeCtx = nullptr;

    for (auto &ctx : _DA_J1CalibrationTable)
    {
        const bool stale = ctx.extAddr != 0 && (now - ctx.stepStart).val > UBISYS_J1_CTX_STALE_MS;

        if (ctx.extAddr == extAddr)
        {
            if (stale)
            {
                J1StartContext(&ctx, extAddr);
            }
            return &ctx;
        }

        if (!freeCtx && (ctx.extAddr == 0 || stale))
        {
            freeCtx = &ctx;
        }
    }

    if (!freeCtx)
    {
        DBG_Printf(DBG_ERROR, "ubisys J1 calibration 0x%016llX: too many calibrations in progress\n", (unsigned long long)extAddr);
        return nullptr;
    }

    J1StartContext(freeCtx, extAddr);
    return freeCtx;
}

/*! Sends a command to the window covering cluster by crafting parameters for sendZclCommand().

    \param writeParameters - DDF write parameters, "ep" is forwarded (default 1) since \p r is the switch
                             sub-device (endpoint 0x02) while the window covering server is on endpoint 0x01
    \param cmd - ZCL command id, UBISYS_J1_CMD_*
    \param fc - ZCL frame control, UBISYS_J1_FC_* or nullptr for a cluster specific command,
                must include manufacturer specific bit 0x04 when \p mf is set
    \param mf - manufacturer code or nullptr
    \param payloadHex - ZCL payload as hex string, empty for no payload

    The commands are sent with APS acknowledged transmission, so that lost frames are retried by the stack.

    \returns true if the request was enqueued.
 */
static bool J1SendZclCommandWrapper(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &writeParameters,
                       const char *cmd, const char *fc, const char *mf, const QString &payloadHex)
{
    QVariantMap params;
    params[QLatin1String("ep")] = writeParameters.toMap().value(QLatin1String("ep"), 1);
    params[QLatin1String("cl")] = QLatin1String("0x0102");
    params[QLatin1String("cmd")] = QLatin1String(cmd);

    if (fc)
    {
        params[QLatin1String("fc")] = QLatin1String(fc);
    }

    if (mf)
    {
        params[QLatin1String("mf")] = QLatin1String(mf);
    }

    if (!payloadHex.isEmpty())
    {
        params[QLatin1String("eval")] = QString(QLatin1String("'%1'")).arg(payloadHex); // JS string literal
    }

    return sendZclCommand(r, item, apsCtrl, params, true).isEnqueued;
}

/*! Checks if the motor has stopped after the command of the current step.

    - At least \p minStepMs must have elapsed since the step started.
    - A state/operationalstatus report received after the step started must be 0.
    - While the last received value is non-zero, the motor is running (no timeout, the J1
      only reports on change, a long travel doesn't produce intermediate reports).
    - If no report was received at all, fall back to the legacy timing.
 */
static bool J1MotorStopped(const Resource *r, const UbisysJ1CalibrationCtx &ctx, int64_t minStepMs)
{
    const auto elapsed = deCONZ::steadyTimeRef() - ctx.stepStart;

    if (elapsed.val < minStepMs)
    {
        return false;
    }

    const ResourceItem *opStatus = r->item(RStateOperationalStatus);

    if (opStatus && opStatus->lastSet().isValid() && opStatus->lastSet() > ctx.stepStartWall)
    {
        return opStatus->toNumber() == 0;
    }

    return elapsed.val >= UBISYS_J1_NO_REPORT_FALLBACK_MS;
}

/*! DDF write function to calibrate the ubisys J1 / J1-R for a new window covering type.

    { "fn": "ubisys:j1calibrate", "ep": endpoint, "state.timeout": seconds, "change.timeout": seconds }

    - endpoint: the window covering server endpoint (1)
    - change.timeout: must cover the whole calibration, e.g. 600

    The calibration takes several minutes and is driven by the StateChange of config/windowcoveringtype.
    Each call performs at most one calibration step, per device progress is kept in _DA_J1CalibrationTable.

    Contract: the function returns false while a calibration is in progress so that the StateChange stays in
    StateCallFunction and calls it again on the next tick. It returns true only after the final
    "leave calibration mode" command has been sent, then the StateChange verifies the window covering type.

    Example: "write": {"fn": "ubisys:j1calibrate", "ep": 1, "state.timeout": 5, "change.timeout": 600}
 */
static bool writeUbisysJ1Calibration(const Resource *r, const ResourceItem *item, deCONZ::ApsController *apsCtrl, const QVariant &writeParameters)
{
    Q_ASSERT(r);
    Q_ASSERT(item);
    Q_ASSERT(apsCtrl);

    const auto rParent = r->parentResource() ? r->parentResource() : r;
    const auto *extAddrItem = rParent->item(RAttrExtAddress);

    if (!extAddrItem)
    {
        return false;
    }

    const uint64_t extAddr = extAddrItem->toNumber();

    const auto type = item->toNumber(); // target value of the StateChange

    if (type < 0 || type > UINT8_MAX)
    {
        return false;
    }

    UbisysJ1CalibrationCtx *ctx = J1GetContext(extAddr);

    if (!ctx)
    {
        return false;
    }

    if (ctx->step != J1StepCleanup && ctx->coveringType != type)
    {
        DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: restart for type %u\n", (unsigned long long)extAddr, unsigned(type));
        J1StartContext(ctx, extAddr); // new request replaces running calibration
    }

    ctx->coveringType = static_cast<uint8_t>(type);

    if (ctx->step == J1StepDone)
    {
        // The StateChange called again, the window covering type couldn't be verified.
        // Don't restart the motor sequence for the lifetime of that StateChange.
        bool ok = false;
        int changeTimeout = writeParameters.toMap().value(QLatin1String("change.timeout")).toInt(&ok);

        if (!ok || changeTimeout <= 0)
        {
            changeTimeout = UBISYS_J1_DEFAULT_CHANGE_TIMEOUT;
        }

        if ((deCONZ::steadyTimeRef() - ctx->stepStart).val < int64_t(changeTimeout) * 1000)
        {
            return false;
        }

        J1StartContext(ctx, extAddr);
    }

    if (DA_ApsUnconfirmedRequestsForExtAddress(extAddr) != 0)
    {
        // Wait for the confirm of the previous step. The commands are sent with APS acknowledged
        // transmission, a retransmission must not arrive after the command of the next step.
        return false;
    }

    // Write attributes payloads: attribute id (little endian), data type, value (little endian)
    const QString leaveCalibration = QLatin1String("1700" "18" "00"); // 0x0017 bitmap8 Mode = 0x00
    const QString enterCalibration = QLatin1String("1700" "18" "02"); // 0x0017 bitmap8 Mode = 0x02 calibration
    const QString prepare = QString::asprintf("0000" "30" "%02X", ctx->coveringType) + // 0x0000 enum8 WindowCoveringType
                            QLatin1String("1000" "21" "0000"   // 0x0010 u16 InstalledOpenLimitLift = 0 cm
                                          "1100" "21" "F000"   // 0x0011 u16 InstalledClosedLimitLift = 240 cm
                                          "1200" "21" "0000"   // 0x0012 u16 InstalledOpenLimitTilt = 0°
                                          "1300" "21" "8403"   // 0x0013 u16 InstalledClosedLimitTilt = 90.0°
                                          "0110" "21" "FFFF"   // 0x1001 u16 LiftToTiltTransitionSteps = invalid
                                          "0210" "21" "FFFF"   // 0x1002 u16 TotalSteps = invalid
                                          "0310" "21" "FFFF"   // 0x1003 u16 LiftToTiltTransitionSteps2 = invalid
                                          "0410" "21" "FFFF"); // 0x1004 u16 TotalSteps2 = invalid

    const auto elapsed = deCONZ::steadyTimeRef() - ctx->stepStart;

    switch (ctx->step)
    {
    case J1StepCleanup:
        if (J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_WRITE_ATTRIBUTES, UBISYS_J1_FC_WRITE, nullptr, leaveCalibration))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 0, write Mode = 0x00 (clear calibration mode of a previous run)\n", (unsigned long long)extAddr);
            J1SetStep(ctx, J1StepPrepare);
        }
        break;

    case J1StepPrepare:
        if (J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_WRITE_ATTRIBUTES, UBISYS_J1_FC_WRITE_MFR, UBISYS_J1_MFR_CODE, prepare))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 1, write WindowCoveringType = %u, reset limits and steps (mf 0x10F2)\n", (unsigned long long)extAddr, ctx->coveringType);
            J1SetStep(ctx, J1StepEnterCalibration);
        }
        break;

    case J1StepEnterCalibration:
        if (J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_WRITE_ATTRIBUTES, UBISYS_J1_FC_WRITE, nullptr, enterCalibration))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 2, write Mode = 0x02 (enter calibration mode)\n", (unsigned long long)extAddr);
            J1SetStep(ctx, J1StepMoveDown);
        }
        break;

    case J1StepMoveDown:
        if (elapsed.val >= 2000 && J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_MOVE_DOWN, nullptr, nullptr, QString()))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 3, move down\n", (unsigned long long)extAddr);
            J1SetStep(ctx, J1StepMoveUp);
        }
        break;

    case J1StepMoveUp:
        if (elapsed.val >= 2000 && J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_MOVE_UP, nullptr, nullptr, QString()))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 4, move up (reverse, search upper bound)\n", (unsigned long long)extAddr);
            J1SetStep(ctx, J1StepSearchLowerBound);
        }
        break;

    case J1StepSearchLowerBound:
        if (J1MotorStopped(r, *ctx, UBISYS_J1_MOTOR_MIN_MS) && J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_MOVE_DOWN, nullptr, nullptr, QString()))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 5, upper bound reached, move down (search lower bound)\n", (unsigned long long)extAddr);
            J1SetStep(ctx, J1StepSearchUpperBound);
        }
        break;

    case J1StepSearchUpperBound:
        if (J1MotorStopped(r, *ctx, UBISYS_J1_MOTOR_MIN_MS) && J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_MOVE_UP, nullptr, nullptr, QString()))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 6, lower bound reached, move up (search upper bound)\n", (unsigned long long)extAddr);
            J1SetStep(ctx, J1StepLeaveCalibration);
        }
        break;

    case J1StepLeaveCalibration:
        if (J1MotorStopped(r, *ctx, UBISYS_J1_MOTOR_MIN_MS) &&
            J1SendZclCommandWrapper(r, item, apsCtrl, writeParameters, UBISYS_J1_CMD_WRITE_ATTRIBUTES, UBISYS_J1_FC_WRITE, nullptr, leaveCalibration))
        {
            DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: step 7, upper bound reached, write Mode = 0x00 (leave calibration mode), verify WindowCoveringType = %u\n", (unsigned long long)extAddr, ctx->coveringType);
            J1SetStep(ctx, J1StepDone);
            return true;
        }
        break;

    default:
        DBG_Printf(DBG_DDF, "ubisys J1 calibration 0x%016llX: unknown step %u, restart calibration\n", (unsigned long long)extAddr, ctx->step);
        J1StartContext(ctx, extAddr);
        break;
    }

    return false;
}

ParseFunction_t DA_GetParseFunction(const QVariant &params)
{
    ParseFunction_t result = nullptr;

    const std::array<ParseFunction, 9> functions =
    {
        ParseFunction("zcl", 1, parseZclAttribute), // Deprecated
        ParseFunction("zcl:attr", 1, parseZclAttribute),
        ParseFunction("zcl:cmd", 1, parseZclAttribute),
        ParseFunction("zcl:cluster", 1, parseZclCluster),
        ParseFunction("xiaomi:special", 1, parseXiaomiSpecial),
        ParseFunction("ias:zonestatus", 1, parseIasZoneNotificationAndStatus),
        ParseFunction("tuya", 1, parseTuyaData),
        ParseFunction("numtostr", 1, parseNumericToString),
        ParseFunction("time", 1, parseAndSyncTime)
    };

    std::string fnName;

    if (params.type() == QVariant::Map)
    {
        const auto params1 = params.toMap();
        if (params1.isEmpty())
        {  }
        else if (params1.contains("fn"))
        {
            fnName = params1["fn"].toString().toStdString();
        }
        else
        {
            fnName = "zcl:attr"; // default
        }
    }

    for (const auto &f : functions)
    {
        if (f.name == fnName)
        {
            result = f.fn;
            break;
        }
    }

    return result;
}

ReadFunction_t DA_GetReadFunction(const QVariant &params)
{
    ReadFunction_t result = nullptr;

    const std::array<ReadFunction, 4> functions =
    {
        ReadFunction("zcl", 1, readZclAttribute), // Deprecated
        ReadFunction("zcl:attr", 1, readZclAttribute),
        ReadFunction("zcl:cmd", 1, sendZclCommand),
        ReadFunction("tuya", 1, readTuyaAllData)
    };

    std::string fnName;

    if (params.type() == QVariant::Map)
    {
        const auto params1 = params.toMap();
        if (params1.isEmpty())
        {  }
        else if (params1.contains("fn"))
        {
            fnName = params1["fn"].toString().toStdString();
        }
        else
        {
            fnName = "zcl:attr"; // default
        }
    }

    for (const auto &f : functions)
    {
        if (f.name == fnName)
        {
            result = f.fn;
            break;
        }
    }

    return result;
}

WriteFunction_t DA_GetWriteFunction(const QVariant &params)
{
    WriteFunction_t result = nullptr;

    const std::array<WriteFunction, 6> functions =
    {
        WriteFunction(QLatin1String("zcl"), 1, writeZclAttribute), // Deprecated
        WriteFunction(QLatin1String("zcl:attr"), 1, writeZclAttribute),
        WriteFunction(QLatin1String("zcl:cmd"), 1, writeZclCommand),
        WriteFunction(QLatin1String("tuya"), 1, writeTuyaData),
		WriteFunction(QLatin1String("cover:openclose"), 1, writeCoverCommand),
        WriteFunction(QLatin1String("ubisys:j1calibrate"), 1, writeUbisysJ1Calibration)
    };

    std::string fnName;

    if (params.type() == QVariant::Map)
    {
        const auto params1 = params.toMap();
        if (params1.isEmpty())
        {  }
        else if (params1.contains("fn"))
        {
            fnName = params1["fn"].toString().toStdString();
        }
        else
        {
            fnName = "zcl:attr"; // default
        }
    }

    for (const auto &f : functions)
    {
        if (f.name == fnName)
        {
            result = f.fn;
            break;
        }
    }

    return result;
}

/* APS core queue tracking

   Track the running APS queue to aid scheduling of new APS requests
   in order to not overhelm the queue. The aim is to execute low priority tasks,
   like polling and binding maintenance, only when the queue is not too busy.
   This leaves room to send high priority commands e.g. to control a light
   without waiting for low priority APS request to be finished.
 */
#define APS_BUSY_TABLE_SIZE 32

struct DA_ReqBusy
{
    uint64_t dstExtAddr;
    int64_t tref;
    uint16_t clusterId;
    uint8_t dstEndpoint;
    uint8_t apsRequestId;
};

static unsigned _DA_ApsUnconfirmedCount = 0;
static DA_ReqBusy _DA_BusyTable[APS_BUSY_TABLE_SIZE];

/*! Returns number of APS requests busy in the core APS queue. */
unsigned DA_ApsUnconfirmedRequests()
{
    return _DA_ApsUnconfirmedCount;
}

/*! Returns number of APS requests, for \p extAddr, busy in the core APS queue. */
unsigned DA_ApsUnconfirmedRequestsForExtAddress(uint64_t extAddr)
{
    unsigned result = 0;

    if (_DA_ApsUnconfirmedCount != 0)
    {
        for (unsigned i = 0; i < APS_BUSY_TABLE_SIZE; i++)
        {
            DA_ReqBusy *e = &_DA_BusyTable[i];

            if (e->tref != 0 && e->dstExtAddr == extAddr)
            {
                result++;
            }

            if (result == _DA_ApsUnconfirmedCount)
            {
                break; // nothing more to count
            }
        }
    }

    return result;
}

/*! Call back when an APS request is put in the core APS queue.
    Record it here to track it until it's confirmed aka done.
 */
void DA_ApsRequestEnqueued(const deCONZ::ApsDataRequest &req)
{
    if (!req.dstAddress().hasExt())
    {
        DBG_Assert(!req.dstAddress().isNwkUnicast());
        return;
    }

    const int64_t now = deCONZ::steadyTimeRef().ref / 1000;

    for (unsigned i = 0; i < APS_BUSY_TABLE_SIZE; i++)
    {
        DA_ReqBusy *e = &_DA_BusyTable[i];

        if (e->tref != 0 && ((now - e->tref) > 60))
        {
            // confirm timeout, should normally not happen
            DBG_Assert(_DA_ApsUnconfirmedCount > 0);
            if (_DA_ApsUnconfirmedCount > 0)
            {
                _DA_ApsUnconfirmedCount--;
            }
            memset(e, 0, sizeof(*e));
        }

        if (e->tref == 0)
        {
            e->dstExtAddr = req.dstAddress().ext();
            e->dstEndpoint = req.dstEndpoint();
            e->apsRequestId = req.id();
            e->clusterId = req.clusterId();
            e->tref = now;
            DBG_Assert(_DA_ApsUnconfirmedCount < APS_BUSY_TABLE_SIZE);
            if (_DA_ApsUnconfirmedCount < APS_BUSY_TABLE_SIZE)
            {
                _DA_ApsUnconfirmedCount++;
            }
            return;
        }
    }
}

/*! Callback when a APS request is confirmed, aka when it has been sent by the
    firmware or an error occured. The actual status isn't considered here, we
    only care that the APS request is 'done'.
 */
void DA_ApsRequestConfirmed(const deCONZ::ApsDataConfirm &conf)
{
    if (!conf.dstAddress().hasExt())
    {
        return;
    }

    if (_DA_ApsUnconfirmedCount != 0)
    {
        for (unsigned i = 0; i < APS_BUSY_TABLE_SIZE; i++)
        {
            DA_ReqBusy *e = &_DA_BusyTable[i];
            if (e->apsRequestId != conf.id()) continue;
            if (e->dstExtAddr != conf.dstAddress().ext()) continue;
            if (e->dstEndpoint != conf.dstEndpoint()) continue;

            memset(e, 0, sizeof(*e));
            _DA_ApsUnconfirmedCount--;
            return;
        }
    }
}
